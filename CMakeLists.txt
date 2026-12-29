set(REQUIRES
    "my-audio-player"   # AudioSink / PcmFormat
    "freertos"
)
set(PRIV_REQUIRES "")

idf_component_register(
    SRCS
        "src/my_audio_mixer.cc"
    INCLUDE_DIRS
        "include"
    REQUIRES
        ${REQUIRES}
    PRIV_REQUIRES           #[[ 只在 .cc 中用到的组件 ]]
        ${PRIV_REQUIRES}
)
