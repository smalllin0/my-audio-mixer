# my-audio-mixer

**MIMO 音频混音矩阵（N 路输入 × M 路输出）**：把多路**已归一化 PCM**按增益矩阵`G[in][out]` 加权求和，经统一帧时钟写到多路 `AudioSink`。让路 / ducking 用「增益矩阵 + 淡变」表达，不另建策略机。

```text
输入 0 ────┐                      ┌── 输出 0（AudioSink*）
输入 1 ────┤    ┌─────────────┐   ├── 输出 1（AudioSink*）
  ...      ├──▶│  G[in][out] │──▶ │
输入 N-1 ──┘    │ 统一帧时钟   │   └── 输出 M-1（AudioSink*）
                └─────────────┘

out[j][n] = Σ_i ( in[i][n] × G[i][j] ) × output_gain[j] × master_gain
```

## 组件功能

1. N×M 增益矩阵、统一帧时钟逐帧相加、软/硬限幅
2. 每路输入一个 `AudioSink` 适配器，可直接挂 `my-audio-player` / `MyPlayer`
3. 增益淡变（`RampGain`）表达 ducking / 切轨，避免咔哒
4. 欠载补静音 + 限幅/欠载计数诊断

与 `my-audio-player` / `my-player` 的关系：两者产出「格式归一化 PCM」，本组件接收这些 PCM做路由与相加；`my-audio-mixer` 是 `AudioSink` 之上的输出复用/混音层。

## 使用指南

```cpp
#include "my_audio_mixer.h"

MyAudioMixer::Config cfg;
cfg.format = {.sample_rate = 44100, .bits_per_sample = 16, .channels = 2};
MyAudioMixer mixer;
mixer.Init(cfg);

mixer.AddInput(0);                 // TTS 轨（直接推 PCM）
mixer.AddInput(1);                 // 音乐轨（挂 my-audio-player）
mixer.AddOutput(0, &codec_sink);   // 唯一扬声器输出

mixer.SetGain(0, 0, 1.0f);         // TTS -> Speaker
mixer.SetGain(1, 0, 0.8f);         // 音乐 -> Speaker
mixer.Start();

mixer.WriteInput(0, tts_pcm, tts_bytes);   // TTS 直接推
// 音乐轨：player_cfg.sink = mixer.InputSink(1);

// AI 说话时把音乐压低（ducking），淡入 50 ms
mixer.RampGain(1, 0, 0.2f, 50);
mixer.RampGain(1, 0, 0.8f, 200);

mixer.Stop();
```

## 驱动方式

​	`Step()` 按输出 sink 实际接收的字节数消费输入（写多少帧消费多少帧）：写不下时输入ring 留满，`WriteInput()` 返回 0 把背压传回生产者；未写出的帧在下一拍从同一输入位置重新混音，并把增益淡变回滚到已写出的位置以保持连续。

## 配置

| 项 | 默认 | 说明 |
|---|:-:|---|
| `CONFIG_MY_AUDIO_MIXER_MAX_INPUTS` | 4 | 最大输入轨数 N（1–8） |
| `CONFIG_MY_AUDIO_MIXER_MAX_OUTPUTS` | 2 | 最大输出轨数 M（1–8）；M=1 即 N×1 |
| `CONFIG_MY_AUDIO_MIXER_INPUT_RING_FRAMES` | 512 | 每输入轨环形缓冲帧数，写满则部分写入传背压 |
| `CONFIG_MY_AUDIO_MIXER_PUMP_FRAMES` | 240 | 每拍混音帧数（44.1kHz 约 5.4 ms） |
| `CONFIG_MY_AUDIO_MIXER_TASK_STACK` / `_PRIORITY` / `_CORE` | 4096 / 4 / -1 | 内部驱动任务参数 |

## 依赖

```yaml
dependencies:
  idf: ">=5.4"
  smallin/my-audio-player: ">=0.6.0"   # AudioSink / PcmFormat
```
