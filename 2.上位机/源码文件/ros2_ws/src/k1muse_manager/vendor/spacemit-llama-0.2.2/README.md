# SpaceMIT llama.cpp private headers

These unmodified headers match the installed `libllama-common.so` from SpaceMIT
llama.cpp v0.2.2, commit `51c81f90f0b7f15e13d6f10376fbc95da210104e`.
`SOURCE.json` lists their provenance and the minimal include closure.

Only the `k1muse_manager_voice_local` implementation target sees these common
and JSON 3.12 headers. Public headers exchange ordinary strings/configuration;
they expose neither common objects nor JSON objects. The existing intent parser
keeps its system JSON dependency. Do not export these include paths or substitute
system JSON headers for the matching common ABI.

No vendor source is compiled here. Link the official installed llama/ggml/common
libraries; their model/kernel/runtime implementation stays unchanged. Preserve
the upstream LICENSE and the notices within each header.
