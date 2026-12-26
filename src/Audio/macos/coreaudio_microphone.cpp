// coreaudio_microphone.cpp
#include "coreaudio_audio.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>

Moss_Microphone mic;
static Moss_Microphone* g_legacyMicrophone = nullptr;

static void Moss_ResetMicrophoneBuffer(Moss_Microphone* micHandle, uint32_t ringFrames) {
    if (!micHandle)
        return;

    std::lock_guard<std::mutex> lock(micHandle->bufferMutex);
    micHandle->ringFrameCapacity = std::max<uint32_t>(ringFrames, 1);
    micHandle->ringBuffer.assign(micHandle->ringFrameCapacity * micHandle->channels, 0.0f);
    micHandle->readFrame = 0;
    micHandle->writeFrame = 0;
    micHandle->availableFrames = 0;
}

static void Moss_UpdateMicrophoneLevels(Moss_Microphone* micHandle, const float* samples, uint32_t sampleCount) {
    if (!micHandle || !micHandle->voiceMetricsEnabled || !samples || sampleCount == 0)
        return;

    float peak = 0.0f;
    double sumSquares = 0.0;
    for (uint32_t i = 0; i < sampleCount; ++i) {
        const float value = std::clamp(samples[i], -1.0f, 1.0f);
        peak = std::max(peak, std::fabs(value));
        sumSquares += static_cast<double>(value) * static_cast<double>(value);
    }

    const float rms = std::sqrt(static_cast<float>(sumSquares / sampleCount));
    micHandle->levels.rms = rms;
    micHandle->levels.peak = peak;
    micHandle->levels.smoothed_volume = micHandle->levels.smoothed_volume * 0.85f + rms * 0.15f;
    micHandle->levels.voice_activity = std::clamp((micHandle->levels.smoothed_volume - 0.015f) * 16.0f, 0.0f, 1.0f);
}

static void Moss_PushMicrophoneFrames(Moss_Microphone* micHandle, const float* frames, uint32_t frameCount) {
    if (!micHandle || !frames || frameCount == 0 || micHandle->ringFrameCapacity == 0 || micHandle->channels == 0)
        return;

    std::lock_guard<std::mutex> lock(micHandle->bufferMutex);
    for (uint32_t frame = 0; frame < frameCount; ++frame) {
        if (micHandle->availableFrames == micHandle->ringFrameCapacity) {
            micHandle->readFrame = (micHandle->readFrame + 1) % micHandle->ringFrameCapacity;
            micHandle->availableFrames--;
        }

        const uint32_t writeOffset = micHandle->writeFrame * micHandle->channels;
        const uint32_t sourceOffset = frame * micHandle->channels;
        for (uint32_t channel = 0; channel < micHandle->channels; ++channel)
            micHandle->ringBuffer[writeOffset + channel] = frames[sourceOffset + channel];

        micHandle->writeFrame = (micHandle->writeFrame + 1) % micHandle->ringFrameCapacity;
        micHandle->availableFrames++;
    }
}

static void Moss_AudioQueueInputCallback(void* userData, AudioQueueRef queue, AudioQueueBufferRef buffer,
                                         const AudioTimeStamp*, UInt32, const AudioStreamPacketDescription*) {
    Moss_Microphone* micHandle = static_cast<Moss_Microphone*>(userData);
    if (!micHandle || !micHandle->capturing) {
        AudioQueueEnqueueBuffer(queue, buffer, 0, nullptr);
        return;
    }

    const uint32_t sampleCount = static_cast<uint32_t>(buffer->mAudioDataByteSize / sizeof(float));
    const uint32_t frameCount = micHandle->channels ? sampleCount / micHandle->channels : 0;
    float* samples = static_cast<float*>(buffer->mAudioData);

    for (uint32_t i = 0; i < sampleCount; ++i)
        samples[i] = std::clamp(samples[i] * micHandle->micGain, -1.0f, 1.0f);

    Moss_UpdateMicrophoneLevels(micHandle, samples, sampleCount);
    Moss_PushMicrophoneFrames(micHandle, samples, frameCount);
    if (micHandle->micCallback)
        micHandle->micCallback(samples, static_cast<int>(frameCount), micHandle->micUserData);

    AudioQueueEnqueueBuffer(queue, buffer, 0, nullptr);
}

static void Moss_EnumerateMicrophonesInto(Moss_Microphone* micHandle) {
    if (!micHandle)
        return;

    micHandle->microphoneNames.clear();
    AudioObjectPropertyAddress address = {
        kAudioHardwarePropertyDevices,
        kAudioObjectPropertyScopeGlobal,
        kAudioObjectPropertyElementMain
    };
    UInt32 size = 0;
    if (AudioObjectGetPropertyDataSize(kAudioObjectSystemObject, &address, 0, nullptr, &size) != noErr) {
        micHandle->microphoneNames.emplace_back("default");
        return;
    }

    std::vector<AudioDeviceID> devices(size / sizeof(AudioDeviceID));
    if (AudioObjectGetPropertyData(kAudioObjectSystemObject, &address, 0, nullptr, &size, devices.data()) != noErr) {
        micHandle->microphoneNames.emplace_back("default");
        return;
    }

    for (AudioDeviceID device : devices) {
        AudioObjectPropertyAddress streamAddress = {
            kAudioDevicePropertyStreamConfiguration,
            kAudioObjectPropertyScopeInput,
            kAudioObjectPropertyElementMain
        };
        UInt32 streamSize = 0;
        if (AudioObjectGetPropertyDataSize(device, &streamAddress, 0, nullptr, &streamSize) != noErr || streamSize == 0)
            continue;

        std::vector<uint8_t> storage(streamSize);
        AudioBufferList* buffers = reinterpret_cast<AudioBufferList*>(storage.data());
        if (AudioObjectGetPropertyData(device, &streamAddress, 0, nullptr, &streamSize, buffers) != noErr)
            continue;

        UInt32 channels = 0;
        for (UInt32 i = 0; i < buffers->mNumberBuffers; ++i)
            channels += buffers->mBuffers[i].mNumberChannels;
        if (channels == 0)
            continue;

        CFStringRef name = nullptr;
        AudioObjectPropertyAddress nameAddress = {
            kAudioObjectPropertyName,
            kAudioObjectPropertyScopeGlobal,
            kAudioObjectPropertyElementMain
        };
        UInt32 nameSize = sizeof(name);
        if (AudioObjectGetPropertyData(device, &nameAddress, 0, nullptr, &nameSize, &name) == noErr && name) {
            char text[256] = {};
            if (CFStringGetCString(name, text, sizeof(text), kCFStringEncodingUTF8))
                micHandle->microphoneNames.emplace_back(text);
            CFRelease(name);
        }
    }

    if (micHandle->microphoneNames.empty())
        micHandle->microphoneNames.emplace_back("default");
}

void Moss_EnumerateMicrophone() {
    Moss_EnumerateMicrophonesInto(&mic);
}

uint32_t Moss_MicrophoneGetDeviceCount() {
    Moss_EnumerateMicrophonesInto(&mic);
    return static_cast<uint32_t>(mic.microphoneNames.size());
}

const char* Moss_MicrophoneGetDeviceName(uint32_t device_index) {
    Moss_EnumerateMicrophonesInto(&mic);
    if (device_index >= mic.microphoneNames.size())
        return nullptr;
    return mic.microphoneNames[device_index].c_str();
}

Moss_Microphone* Moss_MicrophoneOpen(const Moss_MicrophoneDesc* desc) {
    Moss_MicrophoneDesc defaultDesc{};
    if (!desc)
        desc = &defaultDesc;

    Moss_Microphone* micHandle = new Moss_Microphone();
    micHandle->sampleRate = desc->sample_rate ? desc->sample_rate : 48000;
    micHandle->channels = desc->channels ? desc->channels : 1;
    micHandle->bufferFrames = desc->buffer_frames ? desc->buffer_frames : 480;
    micHandle->voiceMetricsEnabled = desc->enable_voice_metrics;
    Moss_EnumerateMicrophonesInto(micHandle);
    Moss_ResetMicrophoneBuffer(micHandle, desc->ring_buffer_frames ? desc->ring_buffer_frames : micHandle->sampleRate);

    micHandle->inputFormat.mSampleRate = micHandle->sampleRate;
    micHandle->inputFormat.mFormatID = kAudioFormatLinearPCM;
    micHandle->inputFormat.mFormatFlags = kAudioFormatFlagIsFloat | kAudioFormatFlagIsPacked;
    micHandle->inputFormat.mBitsPerChannel = 32;
    micHandle->inputFormat.mChannelsPerFrame = micHandle->channels;
    micHandle->inputFormat.mFramesPerPacket = 1;
    micHandle->inputFormat.mBytesPerFrame = micHandle->channels * sizeof(float);
    micHandle->inputFormat.mBytesPerPacket = micHandle->inputFormat.mBytesPerFrame;

    OSStatus status = AudioQueueNewInput(&micHandle->inputFormat, Moss_AudioQueueInputCallback, micHandle,
                                         nullptr, kCFRunLoopCommonModes, 0, &micHandle->inputQueue);
    if (status != noErr) {
        delete micHandle;
        return nullptr;
    }

    const UInt32 bufferBytes = micHandle->bufferFrames * micHandle->channels * sizeof(float);
    for (AudioQueueBufferRef& inputBuffer : micHandle->inputBuffers) {
        if (AudioQueueAllocateBuffer(micHandle->inputQueue, bufferBytes, &inputBuffer) != noErr) {
            Moss_MicrophoneClose(micHandle);
            return nullptr;
        }
        AudioQueueEnqueueBuffer(micHandle->inputQueue, inputBuffer, 0, nullptr);
    }

    if (desc->start_immediately && !Moss_MicrophoneStart(micHandle)) {
        Moss_MicrophoneClose(micHandle);
        return nullptr;
    }

    return micHandle;
}

void Moss_MicrophoneClose(Moss_Microphone* micHandle) {
    if (!micHandle)
        return;
    Moss_MicrophoneStop(micHandle);
    if (micHandle->inputQueue) {
        AudioQueueDispose(micHandle->inputQueue, true);
        micHandle->inputQueue = nullptr;
    }
    if (micHandle != &mic)
        delete micHandle;
}

bool Moss_MicrophoneStart(Moss_Microphone* micHandle) {
    if (!micHandle || !micHandle->inputQueue || micHandle->capturing)
        return false;
    micHandle->capturing = true;
    return AudioQueueStart(micHandle->inputQueue, nullptr) == noErr;
}

void Moss_MicrophoneStop(Moss_Microphone* micHandle) {
    if (!micHandle || !micHandle->capturing)
        return;
    micHandle->capturing = false;
    if (micHandle->inputQueue)
        AudioQueueStop(micHandle->inputQueue, true);
}

uint32_t Moss_MicrophoneRead(Moss_Microphone* micHandle, float* out_samples, uint32_t max_frames) {
    if (!micHandle || !out_samples || max_frames == 0 || micHandle->channels == 0)
        return 0;

    std::lock_guard<std::mutex> lock(micHandle->bufferMutex);
    const uint32_t framesToRead = std::min(max_frames, micHandle->availableFrames);
    for (uint32_t frame = 0; frame < framesToRead; ++frame) {
        const uint32_t readOffset = micHandle->readFrame * micHandle->channels;
        const uint32_t outputOffset = frame * micHandle->channels;
        for (uint32_t channel = 0; channel < micHandle->channels; ++channel)
            out_samples[outputOffset + channel] = micHandle->ringBuffer[readOffset + channel];
        micHandle->readFrame = (micHandle->readFrame + 1) % micHandle->ringFrameCapacity;
    }
    micHandle->availableFrames -= framesToRead;
    return framesToRead;
}

void Moss_MicrophoneSetGain(Moss_Microphone* micHandle, float gain) { if (micHandle) micHandle->micGain = std::max(0.0f, gain); }
uint32_t Moss_MicrophoneGetSampleRate(Moss_Microphone* micHandle) { return micHandle ? micHandle->sampleRate : 0; }
uint32_t Moss_MicrophoneGetChannels(Moss_Microphone* micHandle) { return micHandle ? micHandle->channels : 0; }
void Moss_MicrophoneSetCallback(Moss_Microphone* micHandle, MicrophoneCallback callback, void* userData) { if (micHandle) { micHandle->micCallback = callback; micHandle->micUserData = userData; } }
Moss_MicrophoneLevels Moss_MicrophoneGetLevels(Moss_Microphone* micHandle) { return micHandle ? micHandle->levels : Moss_MicrophoneLevels{}; }
float Moss_MicrophoneGetLevelRMS(Moss_Microphone* micHandle) { return Moss_MicrophoneGetLevels(micHandle).rms; }
float Moss_MicrophoneGetLevelPeak(Moss_Microphone* micHandle) { return Moss_MicrophoneGetLevels(micHandle).peak; }
float Moss_MicrophoneGetSmoothedVolume(Moss_Microphone* micHandle) { return Moss_MicrophoneGetLevels(micHandle).smoothed_volume; }
float Moss_MicrophoneGetVoiceActivity(Moss_Microphone* micHandle) { return Moss_MicrophoneGetLevels(micHandle).voice_activity; }

bool Moss_IsMicrophoneDeviceReady() { return Moss_MicrophoneGetDeviceCount() > 0; }
int Moss_AudioMicrophoneOpen() { Moss_MicrophoneDesc desc{}; desc.start_immediately = false; g_legacyMicrophone = Moss_MicrophoneOpen(&desc); return g_legacyMicrophone ? 1 : 0; }
void Moss_AudioMicrophoneClose() { Moss_MicrophoneClose(g_legacyMicrophone); g_legacyMicrophone = nullptr; }
void Moss_AudioMicrophonePlay() { Moss_MicrophoneStart(g_legacyMicrophone); }
void Moss_AudioMicrophoneStop() { Moss_MicrophoneStop(g_legacyMicrophone); }
int Moss_AudioMicrophoneID() { return 0; }
bool Moss_AudioSelectMicrophoneDevice(int id) { return id == 0; }
const char* Moss_GetMicrophoneDeviceName(int index) { return Moss_MicrophoneGetDeviceName(static_cast<uint32_t>(index)); }
int Moss_ListMicrophoneDevices() { return static_cast<int>(Moss_MicrophoneGetDeviceCount()); }
void Moss_AudioMicrophoneSetGain(Moss_Microphone* microphone, float gain) { Moss_MicrophoneSetGain(microphone ? microphone : g_legacyMicrophone, gain); }
int Moss_AudioMicrophoneGetSampleRate(Moss_Microphone* microphone) { return static_cast<int>(Moss_MicrophoneGetSampleRate(microphone ? microphone : g_legacyMicrophone)); }
int Moss_AudioMicrophoneGetChannels(Moss_Microphone* microphone) { return static_cast<int>(Moss_MicrophoneGetChannels(microphone ? microphone : g_legacyMicrophone)); }

static uint32_t Moss_AudioSourceReadMossMicrophone(Moss_AudioSource* src, float* out_samples, uint32_t frames) {
    if (!src || !src->userdata || !out_samples || frames == 0)
        return 0;
    return Moss_MicrophoneRead(static_cast<Moss_Microphone*>(src->userdata), out_samples, frames);
}

static void Moss_AudioSourceDestroyMossMicrophone(Moss_AudioSource* src) {
    std::free(src);
}

Moss_AudioSource* Moss_AudioCaptureMicrophone(Moss_Microphone* sourceMic) {
    Moss_Microphone* target = sourceMic ? sourceMic : g_legacyMicrophone;
    if (!target)
        return nullptr;
    Moss_AudioSource* source = static_cast<Moss_AudioSource*>(std::calloc(1, sizeof(Moss_AudioSource)));
    if (!source)
        return nullptr;
    source->type = MOSS_AUDIO_SOURCE_MICROPHONE;
    source->userdata = target;
    source->read = Moss_AudioSourceReadMossMicrophone;
    source->destroy = Moss_AudioSourceDestroyMossMicrophone;
    return source;
}
