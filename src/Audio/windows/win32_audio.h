#ifndef MOSS_WIN32_AUDIO_H
#define MOSS_WIN32_AUDIO_H

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif

#include "../audio_intern.h"

#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <windows.h>
#include <mmsystem.h>
#include <xaudio2.h>
#include <mmdeviceapi.h>
#include <audioclient.h>

// Shared Windows audio backend state. Definitions live in win32_audio.cpp.
extern IXAudio2* g_xaudio2;
extern IXAudio2MasteringVoice* g_masteringVoice;

// WASAPI state shared by the Windows audio translation units.
extern IMMDeviceEnumerator* g_deviceEnumerator;
extern IMMDevice* g_microphoneDevice;
extern IAudioClient* g_audioClient;
extern IAudioCaptureClient* g_captureClient;

// Global speaker pause state used by the legacy speaker API.
extern bool g_SpeakerPaused;


extern std::vector<AudioStream*> g_activeStreams;


struct Moss_Microphone {
    IMMDevice* inputDevice = nullptr;
    IAudioClient* audioClient = nullptr;
    IAudioCaptureClient* captureClient = nullptr;
    WAVEFORMATEX* format = nullptr;

    std::vector<std::wstring> microphoneIds;
    std::vector<std::string> microphoneNames;

    std::atomic<bool> capturing = false;
    std::thread captureThread;

    std::mutex bufferMutex;
    std::vector<float> ringBuffer;
    uint32_t ringFrameCapacity = 0;
    uint32_t readFrame = 0;
    uint32_t writeFrame = 0;
    uint32_t availableFrames = 0;

    uint32_t sampleRate = 48000;
    uint32_t channels = 1;
    uint32_t bufferFrames = 480;
    bool voiceMetricsEnabled = true;

    float micGain = 1.0f;
    Moss_MicrophoneLevels levels{};

    MicrophoneCallback micCallback = nullptr;
    void* micUserData = nullptr;
};

// AudioStreamMicrophone
struct AudioStream {
    IXAudio2SourceVoice* sourceVoice = nullptr;

    Wav* wav = nullptr;
    Moss_Microphone* mic = nullptr;

    bool playing = false;
    bool loop = false;
    float pitch = 1.0f;
    float volume = 1.0f;
    ChannelID channel = 0;

    AudioStreamCallback callback = nullptr;
    void* callbackUser = nullptr;

    AudioStream() = default;
    AudioStream(Wav& WavFile, float volume, float pitch, bool loop);
    ~AudioStream();

    void setPan(float pan);
    void setVolume(float volume);
    void setPitch(float pitch);
    void setLooping(bool loop);
};

struct AudioStream2D {
    AudioStream* stream = nullptr;
    float pan = 0.0f;
    float maxDistance = 100.0f;

    Float2 position{0.0f, 0.0f};

    DistanceModel distanceModel = DistanceModel::LINEAR;
};

struct AudioStream3D {
    AudioStream* stream = nullptr;

    Vec3 position{0.0f, 0.0f, 0.0f};
    Vec3 velocity{0.0f, 0.0f, 0.0f};

    float pan = 0.0f;
    float dopplerScale = 1.0f;
    float maxDistance = 100.0f;
    DistanceModel distanceModel = DistanceModel::LINEAR;
};


struct StreamVoiceCallback : public IXAudio2VoiceCallback {
    AudioStream* stream = nullptr;

    void OnBufferEnd(void*) override {
        if (!stream) return;

        if (stream->loop && stream->wav) {
            XAUDIO2_BUFFER buf{};
            buf.AudioBytes = stream->wav->dataChunkSize;
            buf.pAudioData = (BYTE*)stream->wav->dataBegin;
            buf.Flags = XAUDIO2_END_OF_STREAM;
            stream->sourceVoice->SubmitSourceBuffer(&buf);
        }
        else {
            stream->playing = false;
        }
    }

    // Unused but required
    void OnVoiceProcessingPassStart(UINT32) override {}
    void OnVoiceProcessingPassEnd() override {}
    void OnStreamEnd() override {}
    void OnBufferStart(void*) override {}
    void OnLoopEnd(void*) override {}
    void OnVoiceError(void*, HRESULT) override {}
};


///////////////////////////////////////////////////////



struct Win32Speaker {
    HWAVEOUT hWaveOut = nullptr;
    WAVEFORMATEX format = {};
    WAVEHDR header = {};
    bool isPlaying = false;

    void* audioBuffer = nullptr;
    size_t bufferSize = 0;
};

#endif // MOSS_WIN32_AUDIO_H