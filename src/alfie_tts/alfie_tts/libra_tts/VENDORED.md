# Vendored: Libra TTS

Source: https://github.com/ekambrar100/Libra-TTS at commit
`2642632179db91866041ba1a90d0988705217a09` (package `libra-tts` 0.1.1),
Apache-2.0 (LICENSE here). Reviewed before vendoring: the only network access
is `config.model_dir`'s Hugging Face download, which alfie_tts never reaches
(it always passes a local model folder, see `model_manager.py`).

Kept: `__init__ api config frontend prompt sampling torch_backend` — the CUDA
(PyTorch) path. Left out: `mlx_backend` (Apple), `onnx_backend` (CPU) and
`cli`; `api.LibraTTS` only imports those for the backends we don't use.

Not modified. `../libra_stream.py` re-implements `TorchBackend.generate` for
one streamed utterance and uses `TorchBackend` / `CodecDecoder` internals, so
re-check it if this copy is ever updated. Weights: `Ekam/Libra-TTS` at revision
`a29b9e64155bffd08966f180502ca412cb358c92` (Apache-2.0).
