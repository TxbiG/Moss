// win32_audio.cpp

#include <initguid.h>       // Must precede Windows COM interface headers.
#include "win32_audio.h"
#include <xaudio2.h>
#include <mmdeviceapi.h>
#include <audioclient.h>
#include <functiondiscoverykeys_devpkey.h>
#include <comdef.h>
#include <thread>
#include <algorithm>
#include <atomic>
#include <vector>
#include <fstream>
#include <audiopolicy.h>
#include <string>
#include <new>
#include <cmath>
#include <mmreg.h> // For WAVE_FORMAT_*, WAVEFORMATEXTENSIBLE
#include <ksmedia.h> // For KSDATAFORMAT_SUBTYPE_*

#pragma comment(lib, "ole32.lib")
#pragma comment(lib, "mmdevapi.lib")
#pragma comment(lib, "uuid.lib")

// Shared Windows audio backend objects. Declared extern in win32_audio.h.
IXAudio2* g_xaudio2 = nullptr;
IXAudio2MasteringVoice* g_masteringVoice = nullptr;
IMMDeviceEnumerator* g_deviceEnumerator = nullptr;
IMMDevice* g_microphoneDevice = nullptr;
IAudioClient* g_audioClient = nullptr;
IAudioCaptureClient* g_captureClient = nullptr;
bool g_SpeakerPaused = false;

std::vector<AudioStream*> g_activeStreams;

static AudioSpec_t g_outputSpec{AudioFormat::UNKNOWN, 0, 0};

Vec2* g_activeListener2D = nullptr;
Vec2* g_activeListenerVelocity2D = nullptr;
Vec3* g_activeListener3D = nullptr;
Vec3* g_activeListenerVelocity3D = nullptr;

/*              Reminder
* IMMDeviceEnumerator: an interface in the Windows MMDevice API that provides methods for enumerating (listing) multimedia device resources, specifically audio endpoint devices
* IMMDevice: an interface that represents a multimedia device, specifically, an audio endpoint device in the current implementation
* IAudioClient: allows a client application to manage an audio stream, enabling it to interact with the audio engine for shared or exclusive mode streams
* IAudioRenderClient: enables a client application to write audio data to a rendering endpoint buffer, allowing it to output audio to a sound device
* WAVEFORMATEX: defines the format of waveform-audio data (Wav)
* IMMDeviceCollection: 	Represents a collection of audio devices.
* IMMEndpoint: Represents an audio endpoint device.
*/

void SetAudioListener2D(Vec2* position) { g_activeListener2D = position; }
void SetAudioListener3D(Vec3* position) { g_activeListener3D = position; }
void SetAudioListenerVelocity3D(Vec3* velocity) { g_activeListenerVelocity3D = velocity; }


// Helpers
static AudioSpec_t WaveFormatToSpec(const WAVEFORMATEX *fmt) {
    AudioSpec_t spec {};
    spec.frequency = fmt->nSamplesPerSec;
    spec.channels  = fmt->nChannels;

    switch (fmt->wFormatTag) {
        case WAVE_FORMAT_PCM:
            switch (fmt->wBitsPerSample) {
                case 8:
                    spec.format = AudioFormat::U8;
                    break;
                case 16:
                    spec.format = AudioFormat::S16LE;
                    break;
                case 24:
                    spec.format = AudioFormat::S24LE;
                    break;
                case 32:
                    spec.format = AudioFormat::S32LE;
                    break;
                default:
                    spec.format = AudioFormat::UNKNOWN;
                    break;
            }
            break;

        case WAVE_FORMAT_IEEE_FLOAT:
            switch (fmt->wBitsPerSample) {
                case 32:
                    spec.format = AudioFormat::F32LE;
                    break;
                case 64:
                    spec.format = AudioFormat::F64LE;
                    break;
                default:
                    spec.format = AudioFormat::UNKNOWN;
                    break;
            }
            break;

        case WAVE_FORMAT_EXTENSIBLE: {
            const WAVEFORMATEXTENSIBLE* ext = reinterpret_cast<const WAVEFORMATEXTENSIBLE*>(fmt);
            const GUID& subFormat = ext->SubFormat;

            if (subFormat == KSDATAFORMAT_SUBTYPE_PCM) {
                switch (fmt->wBitsPerSample) {
                    case 16: spec.format = AudioFormat::S16LE; break;
                    case 24: spec.format = AudioFormat::S24LE; break;
                    case 32: spec.format = AudioFormat::S32LE; break;
                    default: spec.format = AudioFormat::UNKNOWN; break;
                }
            }
            else if (subFormat == KSDATAFORMAT_SUBTYPE_IEEE_FLOAT)
            {
                switch (fmt->wBitsPerSample) {
                    case 32: spec.format = AudioFormat::F32LE; break;
                    case 64: spec.format = AudioFormat::F64LE; break;
                    default: spec.format = AudioFormat::UNKNOWN; break;
                }
            }
            else { spec.format = AudioFormat::UNKNOWN; }
            break;
        }

        default:
            spec.format = AudioFormat::UNKNOWN;
            break;
    }

    return spec;
}


// -----------------------------------------------------------------------------
// Pretty‑printer for AudioFormat
// -----------------------------------------------------------------------------
static const char* AudioFormatName(AudioFormat format)
{
    switch (format)
    {
        case AudioFormat::U8:     return "U8";
        case AudioFormat::S8:     return "S8";
        case AudioFormat::S16LE:  return "S16LE";
        case AudioFormat::S16BE:  return "S16BE";
        case AudioFormat::S24LE: return "S24LE";
        case AudioFormat::S32LE:  return "S32LE";
        case AudioFormat::S32BE:  return "S32BE";
        case AudioFormat::F32LE:  return "F32LE";
        case AudioFormat::F32BE:  return "F32BE";
        case AudioFormat::F64BE:  return "F64BE";
        case AudioFormat::F64LE:  return "F64LE";
        default:                  return "UNKNOWN";
    }
}


int Moss_Init_Audio() {
    HRESULT hr;

    // 1. Initialize COM
    hr = CoInitializeEx(nullptr, COINIT_MULTITHREADED);
    if (FAILED(hr)) return 0;

    // 2. Create XAudio2 engine
    hr = XAudio2Create(&g_xaudio2, 0, XAUDIO2_DEFAULT_PROCESSOR);
    if (FAILED(hr)) {
        CoUninitialize();
        return 0;
    }

    // 3. Create MMDeviceEnumerator
    hr = CoCreateInstance(__uuidof(MMDeviceEnumerator), nullptr, CLSCTX_ALL, IID_PPV_ARGS(&g_deviceEnumerator));
    if (FAILED(hr)) {
        g_xaudio2->Release();
        g_xaudio2 = nullptr;
        CoUninitialize();
        return 0;
    }

    // 4. Get default **render** endpoint (for speakers/headset layout!)
    IMMDevice *renderDevice = nullptr;
    hr = g_deviceEnumerator->GetDefaultAudioEndpoint(eRender, eConsole, &renderDevice);
    if (FAILED(hr)) {
        g_deviceEnumerator->Release();
        g_deviceEnumerator = nullptr;
        g_xaudio2->Release();
        g_xaudio2 = nullptr;
        CoUninitialize();
        return 0;
    }

    // 5. Activate IAudioClient for the render endpoint
    IAudioClient *renderClient = nullptr;
    hr = renderDevice->Activate(__uuidof(IAudioClient), CLSCTX_ALL, nullptr,
                                (void**)&renderClient);
    if (FAILED(hr)) {
        renderDevice->Release();
        g_deviceEnumerator->Release();
        g_deviceEnumerator = nullptr;
        g_xaudio2->Release();
        g_xaudio2 = nullptr;
        CoUninitialize();
        return 0;
    }

    // 6. Get the mix format
    WAVEFORMATEX *pwfx = nullptr;
    hr = renderClient->GetMixFormat(&pwfx);
    if (FAILED(hr)) {
        renderClient->Release();
        renderDevice->Release();
        g_deviceEnumerator->Release();
        g_deviceEnumerator = nullptr;
        g_xaudio2->Release();
        g_xaudio2 = nullptr;
        CoUninitialize();
        return 0;
    }

    // 7. Fill output spec from render format
    g_outputSpec = WaveFormatToSpec(pwfx);
    MOSS_INFO("Render format: %d Hz, %d channels, %s", g_outputSpec.frequency, g_outputSpec.channels, AudioFormatName(g_outputSpec.format));

    CoTaskMemFree(pwfx);
    renderClient->Release();
    renderDevice->Release();

    // 8. Create mastering voice using the default device layout
    hr = g_xaudio2->CreateMasteringVoice(&g_masteringVoice);
    if (FAILED(hr)) {
        g_deviceEnumerator->Release();
        g_deviceEnumerator = nullptr;
        g_xaudio2->Release();
        g_xaudio2 = nullptr;
        CoUninitialize();
        return 0;
    }

    // 9. Get default **microphone** device (for voice input)
    hr = g_deviceEnumerator->GetDefaultAudioEndpoint(eCapture, eCommunications, &g_microphoneDevice);
    if (FAILED(hr)) {
        g_masteringVoice->DestroyVoice();
        g_masteringVoice = nullptr;
        g_deviceEnumerator->Release();
        g_deviceEnumerator = nullptr;
        g_xaudio2->Release();
        g_xaudio2 = nullptr;
        CoUninitialize();
        return 0;
    }

    // 10. Activate IAudioClient for capture
    hr = g_microphoneDevice->Activate(IID_IAudioClient, CLSCTX_ALL, nullptr, (void**)&g_audioClient);
    if (FAILED(hr)) {
        g_microphoneDevice->Release();
        g_microphoneDevice = nullptr;
        g_deviceEnumerator->Release();
        g_deviceEnumerator = nullptr;
        g_masteringVoice->DestroyVoice();
        g_masteringVoice = nullptr;
        g_xaudio2->Release();
        g_xaudio2 = nullptr;
        CoUninitialize();
        return 0;
    }

    // 11. Get microphone mix format (not used in g_outputSpec!)
    WAVEFORMATEX *capFormat = nullptr;
    hr = g_audioClient->GetMixFormat(&capFormat);
    if (FAILED(hr)) {
        g_audioClient->Release();
        g_audioClient = nullptr;
        g_microphoneDevice->Release();
        g_microphoneDevice = nullptr;
        g_deviceEnumerator->Release();
        g_deviceEnumerator = nullptr;
        g_masteringVoice->DestroyVoice();
        g_masteringVoice = nullptr;
        g_xaudio2->Release();
        g_xaudio2 = nullptr;
        CoUninitialize();
        return 0;
    }
    constexpr REFERENCE_TIME CAPTURE_BUFFER_TIME = 10 * 1000 * 1000; // 1 second
    hr = g_audioClient->Initialize(AUDCLNT_SHAREMODE_SHARED, 0, CAPTURE_BUFFER_TIME, 0, capFormat, nullptr);
    CoTaskMemFree(capFormat);
    if (FAILED(hr)) {
        g_audioClient->Release();
        g_audioClient = nullptr;
        g_microphoneDevice->Release();
        g_microphoneDevice = nullptr;
        g_deviceEnumerator->Release();
        g_deviceEnumerator = nullptr;
        g_masteringVoice->DestroyVoice();
        g_masteringVoice = nullptr;
        g_xaudio2->Release();
        g_xaudio2 = nullptr;
        CoUninitialize();
        return 0;
    }

    // 12. Get capture client
    hr = g_audioClient->GetService(IID_IAudioCaptureClient, (void**)&g_captureClient);
    if (FAILED(hr)) {
        g_audioClient->Release();
        g_audioClient = nullptr;
        g_microphoneDevice->Release();
        g_microphoneDevice = nullptr;
        g_deviceEnumerator->Release();
        g_deviceEnumerator = nullptr;
        g_masteringVoice->DestroyVoice();
        g_masteringVoice = nullptr;
        g_xaudio2->Release();
        g_xaudio2 = nullptr;
        CoUninitialize();
        return 0;
    }

    // 13. Start capturing
    hr = g_audioClient->Start();
    if (FAILED(hr)) {
        g_captureClient->Release();
        g_captureClient = nullptr;
        g_audioClient->Release();
        g_audioClient = nullptr;
        g_microphoneDevice->Release();
        g_microphoneDevice = nullptr;
        g_deviceEnumerator->Release();
        g_deviceEnumerator = nullptr;
        g_masteringVoice->DestroyVoice();
        g_masteringVoice = nullptr;
        g_xaudio2->Release();
        g_xaudio2 = nullptr;
        CoUninitialize();
        return 0;
    }

    return true;
}

void Moss_Terminate_Audio() {
    if (g_audioClient) { g_audioClient->Stop(); }
    if (g_captureClient) { g_captureClient->Release(); g_captureClient = nullptr; }
    if (g_audioClient) { g_audioClient->Release(); g_audioClient = nullptr; }
    if (g_microphoneDevice) { g_microphoneDevice->Release(); g_microphoneDevice = nullptr; }
    if (g_deviceEnumerator) { g_deviceEnumerator->Release(); g_deviceEnumerator = nullptr; }
    if (g_masteringVoice) { g_masteringVoice->DestroyVoice(); g_masteringVoice = nullptr; }
    if (g_xaudio2) { g_xaudio2->Release(); g_xaudio2 = nullptr; }
    CoUninitialize();
}


// ====================================================================================
AudioStream::AudioStream(Wav& WavFile, float volume, float pitch, bool loop)
    : wav(&WavFile),
      volume(std::clamp(volume, 0.0f, 1.0f)),
      pitch(std::clamp(pitch, XAUDIO2_MIN_FREQ_RATIO, XAUDIO2_MAX_FREQ_RATIO)),
      loop(loop) {
    if (!g_xaudio2 || !wav || !wav->dataBegin || wav->numChannels == 0 ||
        wav->sampleRate == 0 || wav->blockAlign == 0) {
        return;
    }

    WAVEFORMATEX wfx = {};
    wfx.wFormatTag = wav->audioFormat;
    wfx.nChannels = wav->numChannels;
    wfx.nSamplesPerSec = wav->sampleRate;
    wfx.nAvgBytesPerSec = wav->byteRate;
    wfx.nBlockAlign = wav->blockAlign;
    wfx.wBitsPerSample = wav->bitsPerSample;
    wfx.cbSize = 0;

    HRESULT hr = g_xaudio2->CreateSourceVoice(&sourceVoice, &wfx, 0, XAUDIO2_DEFAULT_FREQ_RATIO, nullptr, nullptr, nullptr);
    if (FAILED(hr)) {
        MOSS_ERROR("CreateSourceVoice failed: 0x%08X", hr);
        sourceVoice = nullptr;
        return;
    }

    XAUDIO2_BUFFER buffer = {};
    buffer.AudioBytes = wav->dataChunkSize;
    buffer.pAudioData = reinterpret_cast<BYTE*>(wav->dataBegin);
    buffer.Flags = XAUDIO2_END_OF_STREAM;
    buffer.LoopCount = loop ? XAUDIO2_LOOP_INFINITE : 0;

    const HRESULT submitHr = sourceVoice->SubmitSourceBuffer(&buffer);
    if (FAILED(submitHr)) {
        MOSS_ERROR("SubmitSourceBuffer failed: 0x%08X", static_cast<unsigned int>(submitHr));
        sourceVoice->DestroyVoice();
        sourceVoice = nullptr;
    }
}

AudioStream::~AudioStream() {
    if (sourceVoice) {
        sourceVoice->DestroyVoice();
        sourceVoice = nullptr;
    }
}


//HRESULT SetChannelVolumes( UINT32 Channels, const float* pVolumes, UINT32 OperationSet = XAUDIO2_COMMIT_NOW);

void AudioStream::setPan(float pan) {
    if (!sourceVoice) {
        return;
    }

    pan = std::clamp(pan, -1.0f, 1.0f);

    XAUDIO2_VOICE_DETAILS details{};
    sourceVoice->GetVoiceDetails(&details);
    if (details.InputChannels < 2) {
        return;
    }

    std::vector<float> volumes(details.InputChannels, 1.0f);
    volumes[0] = pan > 0.0f ? 1.0f - pan : 1.0f;
    volumes[1] = pan < 0.0f ? 1.0f + pan : 1.0f;

    const HRESULT hr = sourceVoice->SetChannelVolumes(
        details.InputChannels, volumes.data(), XAUDIO2_COMMIT_NOW);
    if (FAILED(hr)) {
        MOSS_ERROR("SetChannelVolumes failed: 0x%08X", static_cast<unsigned int>(hr));
    }
}

void AudioStream::setVolume(float volume) {
    this->volume = std::clamp(volume, 0.0f, 1.0f);
    if (sourceVoice) {
        sourceVoice->SetVolume(this->volume, XAUDIO2_COMMIT_NOW);
    }
}

void AudioStream::setPitch(float pitch) {
    this->pitch = std::clamp(pitch, XAUDIO2_MIN_FREQ_RATIO, XAUDIO2_MAX_FREQ_RATIO);
    if (sourceVoice) {
        sourceVoice->SetFrequencyRatio(this->pitch, XAUDIO2_COMMIT_NOW);
    }
}

void AudioStream::setLooping(bool loop) { this->loop = loop; }

// Used for 2D and 3D pan
void BuildPanMatrix(UINT32 srcCh, UINT32 dstCh, float pan, float volume, std::vector<float>& outMatrix) {
    std::vector<float> gains = AudioPan(dstCh, pan);
    outMatrix.resize(srcCh * dstCh, 0.f);

    for (UINT32 s = 0; s < srcCh; ++s) {
        for (UINT32 d = 0; d < dstCh; ++d) {
            outMatrix[s * dstCh + d] = gains[d] * volume;
        }
    }
}


// AudioStream3D implementation
// ---------------------------------------------------------------------------
// helpers -------------------------------------------------------------------
static bool ClampAndLogHR(HRESULT hr, const char* call) {
    if (FAILED(hr))
    {
        MOSS_ERROR("%s failed 0x%08X", call, hr);
        return false;
    }
    return true;
}

// Build a srcCh × dstCh matrix that applies volume and pan (constant‑power).
static void CalcStereoMatrix3D(UINT32 srcCh, UINT32 dstCh, float pan, float vol, std::vector<float>& mtx) {
    mtx.assign(srcCh * dstCh, 0.0f);

    float l = (1.0f - pan) * 0.5f * vol;   // pan −1 → l=1,r=0
    float r = (1.0f + pan) * 0.5f * vol;   // pan +1 → l=0,r=1

    for (UINT32 s = 0; s < srcCh; ++s)
    {
        mtx[s * dstCh + 0] = l;
        if (dstCh > 1) mtx[s * dstCh + 1] = r;
    }
}
// ---------------------------------------------------------------------------
/*
e.g.
AudioResult r = Compute2DAudioWithReflections(source, listener, walls);

// XAudio2 stereo matrix: source L/R -> output L/R
float matrix[2][2];

// Constant-power mapping
matrix[0][0] = r.left;   // source L -> output L
matrix[0][1] = r.right;  // source L -> output R
matrix[1][0] = r.left;   // source R -> output L
matrix[1][1] = r.right;  // source R -> output R

srcVoice->SetOutputMatrix(masteringVoice, 2, 2, &matrix[0][0]);


// Keeps the audio smooth avoid clicks
static float prevLeft = 0.0f, prevRight = 0.0f;
float smoothL = prevLeft * 0.9f + r.left * 0.1f;
float smoothR = prevRight * 0.9f + r.right * 0.1f;

matrix[0][0] = smoothL;
matrix[0][1] = smoothR;
matrix[1][0] = smoothL;
matrix[1][1] = smoothR;

prevLeft = smoothL;
prevRight = smoothR;
*/

/*
float leftBuffer[1024];
float rightBuffer[1024];
float leftGain, rightGain;

ProcessSoundDirect(
    physics,
    source,
    listener,
    srcVel,
    listenerVel,
    monoInput,
    1024,
    leftBuffer,
    rightBuffer,
    leftGain,
    rightGain
);

// Submit matrix directly
float matrix[2] = { leftGain, rightGain };
voice->SetOutputMatrix(masteringVoice, 2, 2, matrix);
*/
// ====================================================================================

static MicrophoneCallback g_microphoneCallback = nullptr;
static AudioStreamCallback g_streamCallback = nullptr;

void Moss_AudioUpdate(float) {
    for (auto* s : g_activeStreams) {
        if (!s || !s->sourceVoice) continue;

        XAUDIO2_VOICE_STATE state{};
        s->sourceVoice->GetState(&state);

        if (s->playing && state.BuffersQueued == 0 && !s->loop) {
            s->playing = false;
        }
    }
}


Moss_AudioSource* Moss_AudioLoadWav() {
    // Legacy compatibility entry point: no filename is available.
    return nullptr;
}

Moss_AudioSource* Moss_AudioLoadWavFile(const char* filename) {
    return Moss_AudioLoadWaveSourceShared(filename);
}

Moss_AudioSource* Moss_AudioLoadOgg(const char* filename, AudioLoadType type) {
    return Moss_AudioDecodeWithRegisteredDecoderShared(
        Moss_AudioEncodedFormat::OGG, filename, type);
}

Moss_AudioSource* Moss_AudioLoadMP3(const char* filename) {
    return Moss_AudioDecodeWithRegisteredDecoderShared(
        Moss_AudioEncodedFormat::MP3, filename, AudioLoadType::FULLY_LOADED);
}

bool Moss_AudioRegisterDecoder(
    Moss_AudioEncodedFormat format,
    Moss_AudioDecodeCallback callback,
    void* userdata)
{
    return Moss_AudioRegisterDecoderShared(format, callback, userdata);
}

void Moss_AudioSourceDestroy(Moss_AudioSource* source) {
    if (source && source->destroy) {
        source->destroy(source);
    }
}

// Audio-effect lifetime helpers. The shared DSP implementation supplies
// AudioEffect_GetProcess and AudioEffect_AllocateState in audio_intern.h.
static void Moss_Win32AudioEffectInitialise(AudioEffect* effect, AudioEffectType type) {
    if (!effect) {
        return;
    }

    effect->type = type;
    effect->process = AudioEffect_GetProcess(type);
    effect->state = AudioEffect_AllocateState(type);
    effect->next = nullptr;
}

static void Moss_Win32AudioEffectReleaseState(AudioEffect* effect) {
    if (!effect || !effect->state) {
        return;
    }

    switch (effect->type) {
        case AudioEffectType::DELAY:
        case AudioEffectType::ECHO: {
            DelayState* state = static_cast<DelayState*>(effect->state);
            std::free(state->buffer);
            break;
        }
        case AudioEffectType::REVERB: {
            ReverbState* state = static_cast<ReverbState*>(effect->state);
            for (uint32_t i = 0; i < 4; ++i) {
                std::free(state->buffers[i]);
            }
            break;
        }
        case AudioEffectType::FLANGE: {
            FlangeState* state = static_cast<FlangeState*>(effect->state);
            std::free(state->buffer);
            break;
        }
        default:
            break;
    }

    std::free(effect->state);
    effect->state = nullptr;
    effect->process = nullptr;
    effect->next = nullptr;
}

// Effects
AudioEffect Moss_AudioCreateEffect(AudioEffectType type) {
    AudioEffect effect{};
    Moss_Win32AudioEffectInitialise(&effect, type);
    return effect;
}

void Moss_AudioCreateEffect(AudioEffect* effect, const char* paramName, float value) {
    if (!effect || !paramName) {
        return;
    }
    Moss_AudioEffectSetParameter(effect, paramName, value);
}

void Moss_AudioRemoveEffect(AudioEffect* effect) {
    Moss_Win32AudioEffectReleaseState(effect);
}

// Channel
ChannelID Moss_AudioCreateChannel(ChannelID channel) {
    if (channel == CHANNEL_INVALID) {
        return CHANNEL_INVALID;
    }

    const auto existing = g_channels.find(channel);
    if (existing != g_channels.end()) {
        return channel;
    }

    AudioChannel newChannel{};
    newChannel.id = channel;
    newChannel.parent = CHANNEL_INVALID;
    newChannel.volume = 1.0f;
    newChannel.muted = 0;
    newChannel.effects = nullptr;

    g_channels.emplace(channel, newChannel);
    return channel;
}

void Audio_RemoveChannel(ChannelID channel) {
    if (channel == CHANNEL_INVALID) {
        return;
    }

    const auto it = g_channels.find(channel);
    if (it == g_channels.end()) {
        return;
    }

    AudioEffect* effect = it->second.effects;
    while (effect) {
        AudioEffect* next = effect->next;
        Moss_Win32AudioEffectReleaseState(effect);
        effect = next;
    }

    g_channels.erase(it);
}

ChannelID Moss_AudioGetMasterChannel() {
    return CHANNEL_INVALID;
}

void Moss_AudioSetChannelVolume(ChannelID channel, float volume) {
    AudioChannel* audioChannel = Moss_AudioGetChannel(channel);
    if (!audioChannel) {
        return;
    }

    audioChannel->volume = std::clamp(volume, 0.0f, 1.0f);
}

void Moss_AudioSetChannelMute(ChannelID channel, bool mute) {
    AudioChannel* audioChannel = Moss_AudioGetChannel(channel);
    if (!audioChannel) {
        return;
    }

    audioChannel->muted = mute ? 1u : 0u;
}

void Moss_AudioAddChannelEffect(ChannelID channel, AudioEffect* effect) {
    AudioChannel* audioChannel = Moss_AudioGetChannel(channel);
    if (!audioChannel || !effect) {
        return;
    }

    effect->next = nullptr;
    if (!audioChannel->effects) {
        audioChannel->effects = effect;
        return;
    }

    AudioEffect* tail = audioChannel->effects;
    while (tail->next) {
        tail = tail->next;
    }
    tail->next = effect;
}

void Moss_AudioRemoveChannelEffect(ChannelID channel, AudioEffect* effect) {
    AudioChannel* audioChannel = Moss_AudioGetChannel(channel);
    if (!audioChannel || !effect) {
        return;
    }

    AudioEffect** current = &audioChannel->effects;
    while (*current) {
        if (*current == effect) {
            *current = effect->next;
            effect->next = nullptr;
            return;
        }
        current = &(*current)->next;
    }
}

void Moss_AudioRemoveAllChannelEffects(ChannelID channel) {
    AudioChannel* audioChannel = Moss_AudioGetChannel(channel);
    if (!audioChannel) {
        return;
    }

    AudioEffect* effect = audioChannel->effects;
    audioChannel->effects = nullptr;

    while (effect) {
        AudioEffect* next = effect->next;
        Moss_Win32AudioEffectReleaseState(effect);
        effect = next;
    }
}

static bool Moss_AudioSubmitWavBuffer(AudioStream* audiostream) {
    if (!audiostream || !audiostream->sourceVoice || !audiostream->wav ||
        !audiostream->wav->dataBegin || audiostream->wav->dataChunkSize == 0) {
        return false;
    }

    XAUDIO2_BUFFER buffer{};
    buffer.AudioBytes = audiostream->wav->dataChunkSize;
    buffer.pAudioData = reinterpret_cast<const BYTE*>(audiostream->wav->dataBegin);
    buffer.Flags = XAUDIO2_END_OF_STREAM;
    buffer.LoopCount = audiostream->loop ? XAUDIO2_LOOP_INFINITE : 0;

    const HRESULT hr = audiostream->sourceVoice->SubmitSourceBuffer(&buffer);
    if (FAILED(hr)) {
        MOSS_ERROR("SubmitSourceBuffer failed: 0x%08X", static_cast<unsigned int>(hr));
        return false;
    }
    return true;
}

AudioStream* Moss_AudioStreamCreate() {
    AudioStream* stream = new (std::nothrow) AudioStream{};
    if (!stream) {
        return nullptr;
    }

    g_activeStreams.push_back(stream);
    return stream;
}

void Moss_AudioStreamPlay(AudioStream* audiostream) {
    if (!audiostream || !audiostream->sourceVoice || audiostream->playing) {
        return;
    }

    XAUDIO2_VOICE_STATE state{};
    audiostream->sourceVoice->GetState(&state, XAUDIO2_VOICE_NOSAMPLESPLAYED);

    if (state.BuffersQueued == 0 && audiostream->wav) {
        if (!Moss_AudioSubmitWavBuffer(audiostream)) {
            return;
        }
    }

    HRESULT hr = audiostream->sourceVoice->SetVolume(
        std::clamp(audiostream->volume, 0.0f, 1.0f));
    if (FAILED(hr)) {
        MOSS_ERROR("SetVolume failed: 0x%08X", static_cast<unsigned int>(hr));
        return;
    }

    hr = audiostream->sourceVoice->SetFrequencyRatio(
        std::clamp(audiostream->pitch, XAUDIO2_MIN_FREQ_RATIO, XAUDIO2_MAX_FREQ_RATIO));
    if (FAILED(hr)) {
        MOSS_ERROR("SetFrequencyRatio failed: 0x%08X", static_cast<unsigned int>(hr));
        return;
    }

    hr = audiostream->sourceVoice->Start(0, XAUDIO2_COMMIT_NOW);
    if (FAILED(hr)) {
        MOSS_ERROR("SourceVoice::Start failed: 0x%08X", static_cast<unsigned int>(hr));
        return;
    }

    audiostream->playing = true;
}

void Moss_AudioStreamStop(AudioStream* audiostream) {
    if (!audiostream || !audiostream->sourceVoice) {
        return;
    }

    audiostream->sourceVoice->Stop(0, XAUDIO2_COMMIT_NOW);
    audiostream->sourceVoice->FlushSourceBuffers();
    audiostream->playing = false;

    // Queue the WAV again so the next Play starts from the beginning.
    if (audiostream->wav) {
        Moss_AudioSubmitWavBuffer(audiostream);
    }
}

void Moss_AudioStreamSetVolume(AudioStream* audiostream, float volume) {
    if (!audiostream) {
        return;
    }

    audiostream->volume = std::clamp(volume, 0.0f, 1.0f);
    if (audiostream->sourceVoice) {
        const HRESULT hr = audiostream->sourceVoice->SetVolume(audiostream->volume);
        if (FAILED(hr)) {
            MOSS_ERROR("SetVolume failed: 0x%08X", static_cast<unsigned int>(hr));
        }
    }
}

void Moss_AudioStreamSetPitch(AudioStream* audiostream, float pitch) {
    if (!audiostream) {
        return;
    }

    audiostream->pitch = std::clamp(
        pitch, XAUDIO2_MIN_FREQ_RATIO, XAUDIO2_MAX_FREQ_RATIO);

    if (audiostream->sourceVoice) {
        const HRESULT hr = audiostream->sourceVoice->SetFrequencyRatio(audiostream->pitch);
        if (FAILED(hr)) {
            MOSS_ERROR("SetFrequencyRatio failed: 0x%08X", static_cast<unsigned int>(hr));
        }
    }
}

void Moss_AudioStreamSetPlaybackRate(AudioStream* audiostream, float rate) {
    Moss_AudioStreamSetPitch(audiostream, rate);
}

void Moss_AudioStreamSetPan(AudioStream* audiostream, float pan) {
    if (audiostream) {
        audiostream->setPan(std::clamp(pan, -1.0f, 1.0f));
    }
}

void Moss_AudioStreamSetLoop(AudioStream* audiostream, bool loop) {
    if (!audiostream) {
        return;
    }

    if (audiostream->loop == loop) {
        return;
    }

    audiostream->loop = loop;

    // Apply the new loop mode to the currently queued WAV buffer.
    if (audiostream->sourceVoice && audiostream->wav) {
        const bool wasPlaying = audiostream->playing;
        audiostream->sourceVoice->Stop(0, XAUDIO2_COMMIT_NOW);
        audiostream->sourceVoice->FlushSourceBuffers();
        audiostream->playing = false;

        if (Moss_AudioSubmitWavBuffer(audiostream) && wasPlaying) {
            if (SUCCEEDED(audiostream->sourceVoice->Start(0, XAUDIO2_COMMIT_NOW))) {
                audiostream->playing = true;
            }
        }
    }
}

void Moss_AudioStreamRemove(AudioStream* audiostream) {
    if (!audiostream) {
        return;
    }

    Moss_AudioStreamStop(audiostream);

    if (audiostream->sourceVoice) {
        audiostream->sourceVoice->DestroyVoice();
        audiostream->sourceVoice = nullptr;
    }

    const auto it = std::remove(g_activeStreams.begin(), g_activeStreams.end(), audiostream);
    g_activeStreams.erase(it, g_activeStreams.end());

    delete audiostream;
}

static float Moss_AudioDistanceGain(
    float distance,
    float maxDistance,
    DistanceModel model)
{
    if (!std::isfinite(distance) || distance < 0.0f) {
        return 0.0f;
    }

    if (!std::isfinite(maxDistance) || maxDistance <= 0.0f) {
        return distance <= 0.0f ? 1.0f : 0.0f;
    }

    if (distance >= maxDistance) {
        return 0.0f;
    }

    switch (model) {
        case DistanceModel::INVERSE:
            return (1.0f / (1.0f + distance)) /
                   (1.0f / (1.0f + maxDistance));
        case DistanceModel::EXPONENTIAL:
            return std::exp(-distance / maxDistance);
        case DistanceModel::LINEAR:
        default:
            return std::clamp(1.0f - distance / maxDistance, 0.0f, 1.0f);
    }
}

static UINT32 Moss_AudioStreamChannelCount(const AudioStream* audiostream) {
    if (!audiostream || !audiostream->wav || audiostream->wav->numChannels == 0) {
        return 1;
    }
    return static_cast<UINT32>(audiostream->wav->numChannels);
}

static bool Moss_AudioApplySpatialMatrix(
    AudioStream* stream,
    float pan,
    float gain)
{
    if (!stream || !stream->sourceVoice || !g_masteringVoice ||
        g_outputSpec.channels <= 0) {
        return false;
    }

    const UINT32 sourceChannels = Moss_AudioStreamChannelCount(stream);
    const UINT32 destinationChannels = static_cast<UINT32>(g_outputSpec.channels);

    std::vector<float> matrix;
    BuildPanMatrix(sourceChannels, destinationChannels,
                   std::clamp(pan, -1.0f, 1.0f),
                   std::clamp(gain, 0.0f, 1.0f),
                   matrix);

    const HRESULT hr = stream->sourceVoice->SetOutputMatrix(
        g_masteringVoice,
        sourceChannels,
        destinationChannels,
        matrix.data(),
        XAUDIO2_COMMIT_NOW);

    if (FAILED(hr)) {
        MOSS_ERROR("SetOutputMatrix failed: 0x%08X", static_cast<unsigned int>(hr));
        return false;
    }

    // Gain is already included in the output matrix.
    const HRESULT volumeHr = stream->sourceVoice->SetVolume(1.0f, XAUDIO2_COMMIT_NOW);
    if (FAILED(volumeHr)) {
        MOSS_ERROR("SetVolume failed: 0x%08X", static_cast<unsigned int>(volumeHr));
        return false;
    }

    return true;
}

AudioStream2D* Moss_AudioStream2DCreate() {
    AudioStream* stream = Moss_AudioStreamCreate();
    if (!stream) {
        return nullptr;
    }

    AudioStream2D* spatialStream = new (std::nothrow) AudioStream2D{};
    if (!spatialStream) {
        Moss_AudioStreamRemove(stream);
        return nullptr;
    }

    spatialStream->stream = stream;
    return spatialStream;
}

void Moss_AudioStream2DPlay(AudioStream2D* audiostream) {
    if (!audiostream || !audiostream->stream ||
        !audiostream->stream->sourceVoice || !g_activeListener2D) {
        return;
    }

    const float dx = audiostream->position.x - g_activeListener2D->GetX();
    const float dy = audiostream->position.y - g_activeListener2D->GetY();
    const float distance = std::sqrt(dx * dx + dy * dy);
    const float attenuation = Moss_AudioDistanceGain(
        distance, audiostream->maxDistance, audiostream->distanceModel);

    const float pan = std::clamp(
        (audiostream->maxDistance > 0.0f ? dx / audiostream->maxDistance : 0.0f) +
        audiostream->pan,
        -1.0f, 1.0f);

    if (!Moss_AudioApplySpatialMatrix(
            audiostream->stream,
            pan,
            attenuation * audiostream->stream->volume)) {
        return;
    }

    const HRESULT pitchHr = audiostream->stream->sourceVoice->SetFrequencyRatio(
        std::clamp(audiostream->stream->pitch,
                   XAUDIO2_MIN_FREQ_RATIO, XAUDIO2_MAX_FREQ_RATIO));
    if (FAILED(pitchHr)) {
        MOSS_ERROR("SetFrequencyRatio failed: 0x%08X", static_cast<unsigned int>(pitchHr));
        return;
    }

    if (!audiostream->stream->playing) {
        const HRESULT startHr = audiostream->stream->sourceVoice->Start(0, XAUDIO2_COMMIT_NOW);
        if (SUCCEEDED(startHr)) {
            audiostream->stream->playing = true;
        } else {
            MOSS_ERROR("2D source voice start failed: 0x%08X", static_cast<unsigned int>(startHr));
        }
    }
}

void Moss_AudioStream2DStop(AudioStream2D* audiostream) {
    if (audiostream) {
        Moss_AudioStreamStop(audiostream->stream);
    }
}

void Moss_AudioStream2DSetVolume(AudioStream2D* audiostream, float volume) {
    if (audiostream && audiostream->stream) {
        Moss_AudioStreamSetVolume(audiostream->stream, volume);
    }
}

void Moss_AudioStream2DSetPitch(AudioStream2D* audiostream, float pitch) {
    if (audiostream && audiostream->stream) {
        Moss_AudioStreamSetPitch(audiostream->stream, pitch);
    }
}

void Moss_AudioStream2DSetPlaybackRate(AudioStream2D* audiostream, float rate) {
    if (audiostream && audiostream->stream) {
        Moss_AudioStreamSetPlaybackRate(audiostream->stream, rate);
    }
}

void Moss_AudioStream2DSetPan(AudioStream2D* audiostream, float pan) {
    if (audiostream) {
        audiostream->pan = std::clamp(pan, -1.0f, 1.0f);
    }
}

void Moss_AudioStream2DSetPosition(AudioStream2D* audiostream, Float2 position) {
    if (audiostream) {
        audiostream->position = position;
    }
}

void Moss_AudioStream2DSetMaxDistance(AudioStream2D* audiostream, float maxDistance) {
    if (audiostream && std::isfinite(maxDistance)) {
        audiostream->maxDistance = std::max(0.0f, maxDistance);
    }
}

void Moss_AudioStream2DSetLoop(AudioStream2D* audiostream, bool loop) {
    if (audiostream && audiostream->stream) {
        Moss_AudioStreamSetLoop(audiostream->stream, loop);
    }
}

void Moss_AudioStream3DSetPosition(AudioStream2D* audiostream) {
    // Retained for compatibility with the existing public declaration.
    (void)audiostream;
}

void Moss_AudioStream3DSetVelocity(AudioStream2D* audiostream) {
    // Retained for compatibility with the existing public declaration.
    (void)audiostream;
}

void Moss_AudioStream3DSetMaxDistance(AudioStream2D* audiostream) {
    // Retained for compatibility with the existing public declaration.
    (void)audiostream;
}

void Moss_AudioStream2DRemove(AudioStream2D* audiostream) {
    if (!audiostream) {
        return;
    }

    Moss_AudioStreamRemove(audiostream->stream);
    audiostream->stream = nullptr;
    delete audiostream;
}

AudioStream3D* Moss_AudioStream3DCreate() {
    AudioStream* stream = Moss_AudioStreamCreate();
    if (!stream) {
        return nullptr;
    }

    AudioStream3D* spatialStream = new (std::nothrow) AudioStream3D{};
    if (!spatialStream) {
        Moss_AudioStreamRemove(stream);
        return nullptr;
    }

    spatialStream->stream = stream;
    return spatialStream;
}

void Moss_AudioStream3DPlay(AudioStream3D* audiostream) {
    if (!audiostream || !audiostream->stream ||
        !audiostream->stream->sourceVoice || !g_activeListener3D) {
        return;
    }

    const Vec3 relativePosition = audiostream->position - *g_activeListener3D;
    const float distance = relativePosition.Length();
    const float attenuation = Moss_AudioDistanceGain(
        distance, audiostream->maxDistance, audiostream->distanceModel);

    const float pan = std::clamp(
        (audiostream->maxDistance > 0.0f
            ? relativePosition.GetX() / audiostream->maxDistance
            : 0.0f) + audiostream->pan,
        -1.0f, 1.0f);

    if (!Moss_AudioApplySpatialMatrix(
            audiostream->stream,
            pan,
            attenuation * audiostream->stream->volume)) {
        return;
    }

    const Vec3 listenerVelocity = g_activeListenerVelocity3D
        ? *g_activeListenerVelocity3D
        : Vec3::Zero();

    const float doppler = DopplerPitch(
        *g_activeListener3D,
        listenerVelocity,
        audiostream->position,
        audiostream->velocity,
        343.0f,
        std::max(0.01f, audiostream->dopplerScale));

    const float pitch = std::clamp(
        audiostream->stream->pitch * doppler,
        XAUDIO2_MIN_FREQ_RATIO,
        XAUDIO2_MAX_FREQ_RATIO);

    const HRESULT pitchHr = audiostream->stream->sourceVoice->SetFrequencyRatio(
        pitch, XAUDIO2_COMMIT_NOW);
    if (FAILED(pitchHr)) {
        MOSS_ERROR("SetFrequencyRatio failed: 0x%08X", static_cast<unsigned int>(pitchHr));
        return;
    }

    if (!audiostream->stream->playing) {
        const HRESULT startHr = audiostream->stream->sourceVoice->Start(0, XAUDIO2_COMMIT_NOW);
        if (SUCCEEDED(startHr)) {
            audiostream->stream->playing = true;
        } else {
            MOSS_ERROR("3D source voice start failed: 0x%08X", static_cast<unsigned int>(startHr));
        }
    }
}

void Moss_AudioStream3DStop(AudioStream3D* audiostream) {
    if (audiostream) {
        Moss_AudioStreamStop(audiostream->stream);
    }
}

void Moss_AudioStream3DSetVolume(AudioStream3D* audiostream, float volume) {
    if (audiostream && audiostream->stream) {
        Moss_AudioStreamSetVolume(audiostream->stream, volume);
    }
}

void Moss_AudioStream3DSetPitch(AudioStream3D* audiostream, float pitch) {
    if (audiostream && audiostream->stream) {
        Moss_AudioStreamSetPitch(audiostream->stream, pitch);
    }
}

void Moss_AudioStream3DSetPlaybackRate(AudioStream3D* audiostream, float rate) {
    if (audiostream && audiostream->stream) {
        Moss_AudioStreamSetPlaybackRate(audiostream->stream, rate);
    }
}

void Moss_AudioStream3DSetPan(AudioStream3D* audiostream, float pan) {
    if (audiostream) {
        audiostream->pan = std::clamp(pan, -1.0f, 1.0f);
    }
}

void Moss_AudioStream3DSetLoop(AudioStream3D* audiostream, bool loop) {
    if (audiostream && audiostream->stream) {
        Moss_AudioStreamSetLoop(audiostream->stream, loop);
    }
}

void Moss_AudioStream3DSetPosition(AudioStream3D* audiostream) {
    // Retained for source compatibility with the original no-value API.
    (void)audiostream;
}

void Moss_AudioStream3DSetVelocity(AudioStream3D* audiostream) {
    (void)audiostream;
}

void Moss_AudioStream3DSetMaxDistance(AudioStream3D* audiostream) {
    (void)audiostream;
}

void Moss_AudioStream3DSetPosition(AudioStream3D* audiostream, const Vec3& position) {
    if (audiostream) {
        audiostream->position = position;
    }
}

void Moss_AudioStream3DSetVelocity(AudioStream3D* audiostream, const Vec3& velocity) {
    if (audiostream) {
        audiostream->velocity = velocity;
    }
}

void Moss_AudioStream3DSetMaxDistance(AudioStream3D* audiostream, float maxDistance) {
    if (audiostream && std::isfinite(maxDistance)) {
        audiostream->maxDistance = std::max(0.0f, maxDistance);
    }
}

void Moss_AudioStream3DSetDistanceModel(AudioStream3D* audiostream, DistanceModel model) {
    if (audiostream) {
        audiostream->distanceModel = model;
    }
}

void Moss_AudioStream3DRemove(AudioStream3D* audiostream) {
    if (!audiostream) {
        return;
    }

    Moss_AudioStreamRemove(audiostream->stream);
    audiostream->stream = nullptr;
    delete audiostream;
}

// Listeners

AudioListener2D* Moss_AudioCreateAudioListener2D(Float2 position) {
    auto* listener = new (std::nothrow) AudioListener2D{};
    if (!listener) {
        return nullptr;
    }
    listener->position = Vec2(position.x, position.y);
    listener->velocity = Vec2::Zero();
    listener->active = false;
    return listener;
}

AudioListener3D* Moss_AudioCreateAudioListener3D(Float3 position) {
    auto* listener = new (std::nothrow) AudioListener3D{};
    if (!listener) {
        return nullptr;
    }
    listener->position = Vec3(position.x, position.y, position.z);
    listener->velocity = Vec3::Zero();
    listener->active = false;
    return listener;
}

RayAudioListener2D* Moss_AudioCreateRayAudioListener2D(Float2 position) {
    auto* listener = new (std::nothrow) RayAudioListener2D{};
    if (!listener) {
        return nullptr;
    }
    listener->position = Vec2(position.x, position.y);
    listener->velocity = Vec2::Zero();
    listener->active = false;
    return listener;
}

RayAudioListener3D* Moss_AudioCreateRayAudioListener3D(Float3 position) {
    auto* listener = new (std::nothrow) RayAudioListener3D{};
    if (!listener) {
        return nullptr;
    }
    listener->position = Vec3(position.x, position.y, position.z);
    listener->velocity = Vec3::Zero();
    listener->active = false;
    return listener;
}


void Moss_AudioRemoveAudioListener2D(AudioListener2D* listener) {
    if (!listener) return;
    if (g_activeListener2D == &listener->position) g_activeListener2D = nullptr;
    if (g_activeListenerVelocity2D == &listener->velocity) g_activeListenerVelocity2D = nullptr;
    delete listener;
}

void Moss_AudioRemoveAudioListener3D(AudioListener3D* listener) {
    if (!listener) return;
    if (g_activeListener3D == &listener->position) g_activeListener3D = nullptr;
    if (g_activeListenerVelocity3D == &listener->velocity) g_activeListenerVelocity3D = nullptr;
    delete listener;
}

void Moss_AudioRemoveRayAudioListener2D(RayAudioListener2D* listener) { Moss_AudioRemoveAudioListener2D(listener); }
void Moss_AudioRemoveRayAudioListener3D(RayAudioListener3D* listener) { Moss_AudioRemoveAudioListener3D(listener); }



void Moss_AudioActivateAudioListener2D(AudioListener2D* listener, bool activate) {
    if (!listener) return;
    listener->active = activate;
    g_activeListener2D = activate ? &listener->position : nullptr;
    g_activeListenerVelocity2D = activate ? &listener->velocity : nullptr;
}

void Moss_AudioActivateAudioListener3D(AudioListener3D* listener, bool activate) {
    if (!listener) return;
    listener->active = activate;
    g_activeListener3D = activate ? &listener->position : nullptr;
    g_activeListenerVelocity3D = activate ? &listener->velocity : nullptr;
}

void Moss_AudioActivateRayAudioListener2D(RayAudioListener2D* listener, bool activate) { Moss_AudioActivateAudioListener2D(listener, activate); }
void Moss_AudioActivateRayAudioListener3D(RayAudioListener3D* listener, bool activate) { Moss_AudioActivateAudioListener3D(listener, activate); }

void Moss_AudioListenerSetOrientation(AudioListener3D* listener, const Vec3& forward, const Vec3& up) {
    (void)listener;
    (void)forward;
    (void)up;
}


void Moss_AudioStreamSetCallback(AudioStream* stream, AudioStreamCallback callback, void* userData) {
    if (!stream) {
        return;
    }

    stream->callback = callback;
    stream->callbackUser = userData;
}


/*
// Used for 2D and 3D pan
void BuildPanMatrix(UINT32 srcCh, UINT32 dstCh, float pan, float volume, std::vector<float>& outMatrix) {
    std::vector<float> gains = AudioPan(dstCh, pan);
    outMatrix.resize(srcCh * dstCh, 0.f);

    for (UINT32 s = 0; s < srcCh; ++s) {
        for (UINT32 d = 0; d < dstCh; ++d) {
            outMatrix[s * dstCh + d] = gains[d] * volume;
        }
    }
}


// AudioStream3D implementation
// ---------------------------------------------------------------------------
// helpers -------------------------------------------------------------------
static bool ClampAndLogHR(HRESULT hr, const char* call) {
    if (FAILED(hr))
    {
        MOSS_ERROR("%s failed 0x%08X", call, hr);
        return false;
    }
    return true;
}

// Build a srcCh × dstCh matrix that applies volume and pan (constant‑power).
static void CalcStereoMatrix3D(UINT32 srcCh, UINT32 dstCh, float pan, float vol, std::vector<float>& mtx) {
    mtx.assign(srcCh * dstCh, 0.0f);

    float l = (1.0f - pan) * 0.5f * vol;   // pan −1 → l=1,r=0
    float r = (1.0f + pan) * 0.5f * vol;   // pan +1 → l=0,r=1

    for (UINT32 s = 0; s < srcCh; ++s)
    {
        mtx[s * dstCh + 0] = l;
        if (dstCh > 1) mtx[s * dstCh + 1] = r;
    }
}
// ---------------------------------------------------------------------------
/*
e.g.
AudioResult r = Compute2DAudioWithReflections(source, listener, walls);

// XAudio2 stereo matrix: source L/R -> output L/R
float matrix[2][2];

// Constant-power mapping
matrix[0][0] = r.left;   // source L -> output L
matrix[0][1] = r.right;  // source L -> output R
matrix[1][0] = r.left;   // source R -> output L
matrix[1][1] = r.right;  // source R -> output R

srcVoice->SetOutputMatrix(masteringVoice, 2, 2, &matrix[0][0]);


// Keeps the audio smooth avoid clicks
static float prevLeft = 0.0f, prevRight = 0.0f;
float smoothL = prevLeft * 0.9f + r.left * 0.1f;
float smoothR = prevRight * 0.9f + r.right * 0.1f;

matrix[0][0] = smoothL;
matrix[0][1] = smoothR;
matrix[1][0] = smoothL;
matrix[1][1] = smoothR;

prevLeft = smoothL;
prevRight = smoothR;

float leftBuffer[1024];
float rightBuffer[1024];
float leftGain, rightGain;

ProcessSoundDirect(
    physics,
    source,
    listener,
    srcVel,
    listenerVel,
    monoInput,
    1024,
    leftBuffer,
    rightBuffer,
    leftGain,
    rightGain
);

// Submit matrix directly
float matrix[2] = { leftGain, rightGain };
voice->SetOutputMatrix(masteringVoice, 2, 2, matrix);
// ====================================================================================

struct Moss_WavSourceData {
    Wav* wav = nullptr;
    uint32_t byte_offset = 0;
};

static bool Moss_AudioFileLooksLikeWave(const char* filename) {
    if (!filename) {
        return false;
    }
    std::ifstream file(filename, std::ios::binary);
    if (!file.is_open()) {
        return false;
    }
    char header[12]{};
    file.read(header, sizeof(header));
    return file.gcount() == sizeof(header) &&
           std::memcmp(header, "RIFF", 4) == 0 &&
           std::memcmp(header + 8, "WAVE", 4) == 0;
}

static uint32_t Moss_AudioSourceReadWav(Moss_AudioSource* src, float* out_samples, uint32_t frames) {
    if (!src || !src->userdata || !out_samples || frames == 0) {
        return 0;
    }

    Moss_WavSourceData* data = static_cast<Moss_WavSourceData*>(src->userdata);
    Wav* wav = data->wav;
    if (!wav || !wav->dataBegin || wav->numChannels == 0 || wav->bitsPerSample == 0) {
        return 0;
    }

    const uint32_t bytes_per_sample = wav->bitsPerSample / 8u;
    const uint32_t frame_bytes = bytes_per_sample * wav->numChannels;
    if (frame_bytes == 0 || data->byte_offset >= wav->dataChunkSize) {
        return 0;
    }

    const uint32_t available_frames = (wav->dataChunkSize - data->byte_offset) / frame_bytes;
    const uint32_t frames_to_read = std::min(frames, available_frames);
    const uint8_t* bytes = reinterpret_cast<const uint8_t*>(wav->dataBegin + data->byte_offset);

    for (uint32_t frame = 0; frame < frames_to_read; ++frame) {
        for (uint32_t channel = 0; channel < wav->numChannels; ++channel) {
            const uint8_t* sample = bytes + frame * frame_bytes + channel * bytes_per_sample;
            float value = 0.0f;
            if (wav->audioFormat == 3 && wav->bitsPerSample == 32) {
                std::memcpy(&value, sample, sizeof(float));
            } else if (wav->bitsPerSample == 8) {
                value = (static_cast<int>(*sample) - 128) / 128.0f;
            } else if (wav->bitsPerSample == 16) {
                int16_t s = 0;
                std::memcpy(&s, sample, sizeof(s));
                value = static_cast<float>(s) / 32768.0f;
            } else if (wav->bitsPerSample == 32) {
                int32_t s = 0;
                std::memcpy(&s, sample, sizeof(s));
                value = static_cast<float>(s) / 2147483648.0f;
            }
            out_samples[frame * wav->numChannels + channel] = value;
        }
    }

    data->byte_offset += frames_to_read * frame_bytes;
    return frames_to_read;
}

static void Moss_AudioSourceResetWav(Moss_AudioSource* src) {
    if (!src || !src->userdata) {
        return;
    }
    static_cast<Moss_WavSourceData*>(src->userdata)->byte_offset = 0;
}

static Moss_AudioSource* Moss_AudioLoadWaveSourceFromPath(const char* filename) {
    if (!Moss_AudioFileLooksLikeWave(filename)) {
        return nullptr;
    }

    Wav* wav = CreateWav(filename);
    if (!wav) {
        return nullptr;
    }

    Moss_AudioSource* source = static_cast<Moss_AudioSource*>(std::calloc(1, sizeof(Moss_AudioSource)));
    Moss_WavSourceData* data = new (std::nothrow) Moss_WavSourceData();
    if (!source || !data) {
        RemoveWav(wav);
        delete data;
        std::free(source);
        return nullptr;
    }

    data->wav = wav;
    source->type = MOSS_AUDIO_SOURCE_WAV;
    source->userdata = data;
    source->read = Moss_AudioSourceReadWav;
    source->reset = Moss_AudioSourceResetWav;
    source->destroy = Moss_AudioSourceDestroyWav;
    return source;
}
static MicrophoneCallback g_microphoneCallback = nullptr;
static AudioStreamCallback g_streamCallback = nullptr;

void Moss_AudioUpdate(float) {
    for (auto* s : g_activeStreams) {
        if (!s || !s->sourceVoice) continue;

        XAUDIO2_VOICE_STATE state{};
        s->sourceVoice->GetState(&state);

        if (s->playing && state.BuffersQueued == 0 && !s->loop) {
            s->playing = false;
        }
    }
}


bool Moss_AudioRegisterDecoder(Moss_AudioEncodedFormat format, Moss_AudioDecodeCallback callback, void* userdata) {
    return Moss_AudioRegisterDecoderShared(format, callback, userdata);
}

Moss_AudioSource* Moss_AudioLoadWavFile(const char* filename) { return Moss_AudioLoadWaveSourceFromPath(filename); }

Moss_AudioSource* Moss_AudioLoadWav() { return nullptr; }

Moss_AudioSource* Moss_AudioLoadOgg(const char* filename, AudioLoadType type) {
    if (Moss_AudioSource* source = Moss_AudioDecodeWithRegisteredDecoderShared(Moss_AudioEncodedFormat::OGG, filename, type)) {
        return source;
    }
    return Moss_AudioLoadWaveSourceFromPath(filename);
}

Moss_AudioSource* Moss_AudioLoadMP3(const char* filename) {
    if (Moss_AudioSource* source = Moss_AudioDecodeWithRegisteredDecoderShared(Moss_AudioEncodedFormat::MP3, filename, AudioLoadType::FULLY_LOADED)) {
        return source;
    }
    return Moss_AudioLoadWaveSourceFromPath(filename);
}

void Moss_AudioSourceDestroy(Moss_AudioSource* source) {
    if (source && source->destroy) {
        source->destroy(source);
    }
}

static uint32_t Moss_AudioSourceReadMossMicrophone(Moss_AudioSource* src, float* out_samples, uint32_t frames) {
    if (!src || !src->userdata || !out_samples || frames == 0) return 0;
    Moss_Microphone* sourceMic = (Moss_Microphone*)src->userdata;
    return Moss_MicrophoneRead(sourceMic, out_samples, frames);
}

static void Moss_AudioSourceDestroyMossMicrophone(Moss_AudioSource* src) {
    if (!src) return;
    std::free(src);
}

Moss_AudioSource* Moss_AudioCaptureMossMicrophone(Moss_Microphone* sourceMic) {
    if (!sourceMic) return nullptr;
    Moss_AudioSource* source = (Moss_AudioSource*)std::calloc(1, sizeof(Moss_AudioSource));
    if (!source) return nullptr;
    source->type = MOSS_AUDIO_SOURCE_MICROPHONE;
    source->userdata = sourceMic;
    source->read = Moss_AudioSourceReadMossMicrophone;
    source->destroy = Moss_AudioSourceDestroyMossMicrophone;
    return source;
}

// Effects

AudioEffect Moss_AudioCreateEffect(AudioEffectType type) {
    AudioEffect effect{};
    AudioEffect_Init(&effect, type);
    return effect;
}

void Moss_AudioCreateEffect(AudioEffect* effect, const char* paramName, float value) {
    Moss_AudioEffectSetParameter(effect, paramName, value);
}

void Moss_AudioRemoveEffect(AudioEffect* effect) {
    AudioEffect_FreeState(effect);
}

// Channel

ChannelID Moss_AudioCreateChannel(ChannelID channel) { }
void Audio_RemoveChannel(ChannelID channel) { }

ChannelID Moss_AudioGetMasterChannel() { }

void Moss_AudioSetChannelVolume(ChannelID channel, float volume) { }

void Moss_AudioSetChannelMute(ChannelID channel, bool mute) { }

void Moss_AudioAddChannelEffect(ChannelID channel, AudioEffect* effect) { }

void Moss_AudioRemoveChannelEffect(ChannelID channel, AudioEffect* effect) { }

void Moss_AudioRemoveAllChannelEffects(ChannelID channel) { }


AudioStream* Moss_AudioStreamCreate() {
    auto* stream = new AudioStream{};
    g_activeStreams.push_back(stream);
    return stream;
}


void Moss_AudioStreamPlay(AudioStream* audiostream) {
    if (!s || !audiostream->sourceVoice || audiostream->playing) return;
    audiostream->sourceVoice->SetVolume(audiostream->volume);
    audiostream->sourceVoice->SetFrequencyRatio(audiostream->pitch);
    audiostream->sourceVoice->Start();
    audiostream->playing = true;
}

void Moss_AudioStreamStop(AudioStream* audiostream) {
    if (!audiostream || !audiostream->sourceVoice) return;

    audiostream->sourceVoice->Stop();
    audiostream->sourceVoice->FlushSourceBuffers();
    audiostream->playing = false;

    if (audiostream->wav) {
        XAUDIO2_BUFFER buf{};
        buf.AudioBytes = s->wav->dataChunkSize;
        buf.pAudioData = (BYTE*)s->wav->dataBegin;
        buf.Flags = XAUDIO2_END_OF_STREAM;
        audiostream->sourceVoice->SubmitSourceBuffer(&buf);
    }
}


void Moss_AudioStreamSetVolume(AudioStream* audiostream, float volume) { 
    if (!audiostream) return;
    audiostream->volume = std::clamp(volume, 0.0f, 1.0f);
    if (audiostream->sourceVoice) audiostream->sourceVoice->SetVolume(audiostream->volume);
}

void Moss_AudioStreamSetPitch(AudioStream* audiostream, float pitch) {
    if (!audiostream) return;
    audiostream->pitch = std::clamp(pitch, 0.25f, 4.0f);
    if (audiostream->sourceVoice) audiostream->sourceVoice->SetFrequencyRatio(audiostream->pitch);
}

void Moss_AudioStreamSetPlaybackRate(AudioStream* audiostream, float rate) {
    Moss_AudioStreamSetPitch(audiostream, rate);
}

void Moss_AudioStreamSetPan(AudioStream* audiostream, float pan) {
    if (audiostream) audiostream->setPan(std::clamp(pan, -1.0f, 1.0f));
}

void Moss_AudioStreamSetLoop(AudioStream* audiostream, bool loop) { if (audiostream) audiostream->loop = loop; }

void Moss_AudioStreamRemove(AudioStream* audiostream) {
    if (!audiostream) return;

    Moss_AudioStreamStop(audiostream);

    if (audiostream->sourceVoice) {
        audiostream->sourceVoice->DestroyVoice();
        audiostream->sourceVoice = nullptr;
    }

    g_activeStreams.erase(std::remove(g_activeStreams.begin(), g_activeStreams.end(), s),g_activeStreams.end());

    delete audiostream;
}


AudioStream2D* Moss_AudioStream2DCreate() { }

void Moss_AudioStream2DPlay(AudioStream2D* audiostream) { 
    if (!g_activeListener2D || !audiostream->stream.sourceVoice) return;
    Float2 diff;
    diff.x = position.x - (*g_activeListener2D).x;
    diff.y = position.y - (*g_activeListener2D).y;
    float  distance = sqrtf(diff.x*diff.x + diff.y*diff.y);
    float  volume   = std::clamp(1.0f - distance / maxDistance, 0.f, 1.f);
    float  pan      = std::clamp(diff.x / maxDistance, -1.f, 1.f);

    UINT32 srcCh = audiostream->stream.wav.numChannels;
    UINT32 dstCh = g_outputSpec.channels;

    std::vector<float> matrix;
    BuildPanMatrix(srcCh, dstCh, pan, volume, matrix);

    HRESULT hr = audiostream->stream.sourceVoice->SetOutputMatrix( g_masteringVoice, srcCh, dstCh, matrix.data());
    if (FAILED(hr)) { MOSS_ERROR("SetOutputMatrix failed %08X", hr); return; }

    hr = audiostream->stream.sourceVoice->SetVolume(1.0f);
    if (FAILED(hr)) { MOSS_ERROR("SetVolume failed %08X", hr); return; }
}

void Moss_AudioStream2DSetPlaybackRate(AudioStream2D* audiostream, float rate) { if (audiostream) Moss_AudioStreamSetPlaybackRate(&audiostream->stream, rate); }
void Moss_AudioStream2DSetPan(AudioStream2D* audiostream, float pan) { if (audiostream) { audiostream->pan = std::clamp(pan, -1.0f, 1.0f); Moss_AudioStreamSetPan(&audiostream->stream, audiostream->pan); } }

void Moss_AudioStream2DSetLoop(AudioStream2D* audiostream, bool loop) { if (audiostream) Moss_AudioStreamSetLoop(&audiostream->stream, loop); }

AudioStream3D* Moss_AudioStream3DCreate() { }

void Moss_AudioStream3DPlay(AudioStream3D* audiostream) {
    if (!g_activeListener2D || !audiostream->stream.sourceVoice) return;

    // Positioning
    Float2 diff;
    diff.x = position.x - (*g_activeListener2D).x;
    diff.y = position.y - (*g_activeListener2D).y;
    float  distance = sqrtf(diff.x * diff.x + diff.y * diff.y);
    float  volume = std::clamp(1.0f - distance / maxDistance, 0.f, 1.f);
    float  pan = std::clamp(diff.x / maxDistance, -1.f, 1.f);

    // --- Doppler pitch shift ---
    Vec3 listenerPos = Vec3(g_activeListener2D->x, 0.f, g_activeListener2D->y);
    Vec3 listenerVel = Vec3::Zero(); // or get from system
    Vec3 sourcePos   = Vec3(position.x, 0.f, position.y);
    Vec3 sourceVel   = Vec3(g_activeListenerVelocity2D->x, 0.f, g_activeListenerVelocity2D->y);

    float doppler = DopplerPitch(listenerPos, listenerVel, sourcePos, sourceVel);

    // --- Set Doppler pitch ratio ---
    HRESULT hr = audiostream->stream.sourceVoice->SetFrequencyRatio(doppler);
    if (FAILED(hr)) { MOSS_ERROR("SetFrequencyRatio failed %08X", hr); return; }

    // --- Set panning matrix ---
    UINT32 srcCh = audiostream->stream.wav.numChannels;
    UINT32 dstCh = g_outputSpec.channels;

    std::vector<float> matrix;
    BuildPanMatrix(srcCh, dstCh, pan, volume, matrix); // still needed
    hr = audiostream->stream.sourceVoice->SetOutputMatrix( g_masteringVoice, srcCh, dstCh, matrix.data());
    if (FAILED(hr)) { MOSS_ERROR("SetOutputMatrix failed %08X", hr); return; }

    // Set final gain
    hr = audiostream->stream.sourceVoice->SetVolume(1.0f); // global volume here
    if (FAILED(hr)) { MOSS_ERROR("SetVolume failed %08X", hr); return; }

    audiostream->stream.play();
}

void Moss_AudioStream3DSetPlaybackRate(AudioStream3D* audiostream, float rate) { if (audiostream) Moss_AudioStreamSetPlaybackRate(&audiostream->stream, rate); }
void Moss_AudioStream3DSetPan(AudioStream3D* audiostream, float pan) { if (audiostream) { audiostream->pan = std::clamp(pan, -1.0f, 1.0f); Moss_AudioStreamSetPan(&audiostream->stream, audiostream->pan); } }
*/