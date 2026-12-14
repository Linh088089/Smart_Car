# Third-party notices

## Vosk Android

Dependency: `com.alphacephei:vosk-android:0.3.75@aar`.

Vosk API and the official Android demo identify the project as Apache-2.0. See:

- https://github.com/alphacep/vosk-api
- https://github.com/alphacep/vosk-android-demo

The optional `vosk-model-small-vn-0.4` model is listed in the [Vosk model catalog](https://alphacephei.com/vosk/models) under Apache 2.0. It is not included in this repository.

## Sherpa-ONNX runtime and Vietnamese model

- Runtime: [k2-fsa/sherpa-onnx v2.0.3 AAR](https://github.com/k2-fsa/sherpa-onnx/releases/download/v2.0.3/sherpa-onnx-2.0.3.aar). SHA-256 `4c766e2e74c9d33d595338c21fe3b305c73ba45d47e96a235675c33142a2ec50`. The [Sherpa-ONNX source license](https://github.com/k2-fsa/sherpa-onnx/blob/v2.0.3/LICENSE) is Apache-2.0; this does not grant rights to the separate model or replace notices for the AAR's bundled dependencies.
- Model: [Sherpa-ONNX Zipformer Vietnamese 30M INT8, 2026-02-09](https://github.com/k2-fsa/sherpa-onnx/releases/download/asr-models/sherpa-onnx-zipformer-vi-30M-int8-2026-02-09.tar.bz2). SHA-256 `da8b637947091829d7ee9eda23da2a4ec7caa399233a3f4e34eb719fb2ea6b9b`. The archive credits [hynt/Zipformer-30M-RNNT-6000h](https://huggingface.co/hynt/Zipformer-30M-RNNT-6000h), whose [model card at the reviewed revision](https://huggingface.co/hynt/Zipformer-30M-RNNT-6000h/blob/ad6f873b5f5b6ed083821253a88d81afed2505c4/README.md) declares CC BY-NC-ND 4.0. Do not assume commercial use or redistribution of adaptations is permitted. Review the applicable upstream terms before acquiring, converting, using, or distributing the model or an APK that packages it.
- This Git tree does **not** distribute the AAR, model weights, `tokens.txt`, `bpe.model`, derived `bpe.vocab`, or the project's existing hotword list. `prepare_asr.py` verifies downloads and provisions them locally for an authorized build. It requires a separately supplied UTF-8 hotword list; no list is downloaded or inferred.
