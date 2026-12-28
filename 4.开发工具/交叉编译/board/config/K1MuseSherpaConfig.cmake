# KWS integration profile for the fixed sherpa-onnx 1.13.1 static build.
include(CMakeFindDependencyMacro)
find_dependency(Threads)
get_filename_component(_k1_sherpa_prefix "${CMAKE_CURRENT_LIST_DIR}/../../.." ABSOLUTE)
set(_k1_voice_sdk "${CMAKE_SYSROOT}/home/bianbu/AI_SDK/ai-sdk/output/staging")
set(_k1_ort "${CMAKE_SYSROOT}/usr")

if(NOT TARGET K1Muse::SherpaKws)
  add_library(K1Muse::SherpaKws INTERFACE IMPORTED)
  set_property(TARGET K1Muse::SherpaKws PROPERTY INTERFACE_INCLUDE_DIRECTORIES
    "${_k1_sherpa_prefix}/include;${_k1_voice_sdk}/include;${_k1_ort}/include")
  set_property(TARGET K1Muse::SherpaKws PROPERTY INTERFACE_LINK_LIBRARIES
    "-Wl,--start-group;${_k1_sherpa_prefix}/lib/libsherpa-onnx-core.a;${_k1_sherpa_prefix}/lib/libkaldi-decoder-core.a;${_k1_sherpa_prefix}/lib/libsherpa-onnx-kaldifst-core.a;${_k1_sherpa_prefix}/lib/libsherpa-onnx-fstfar.a;${_k1_sherpa_prefix}/lib/libsherpa-onnx-fst.a;${_k1_sherpa_prefix}/lib/libssentencepiece_core.a;${_k1_voice_sdk}/lib/libkaldi-native-fbank-core.a;${_k1_voice_sdk}/lib/libkissfft-float.a;-Wl,--end-group;${_k1_ort}/lib/libonnxruntime.so;Threads::Threads;${CMAKE_DL_LIBS};m")
endif()
unset(_k1_sherpa_prefix)
unset(_k1_voice_sdk)
unset(_k1_ort)
