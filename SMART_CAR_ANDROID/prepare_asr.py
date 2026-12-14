#!/usr/bin/env python3
"""Provision the exact upstream ASR inputs locally without redistributing them."""

import argparse
import hashlib
import math
from pathlib import Path
import struct
import tarfile

AAR = 'sherpa-onnx-2.0.3.aar'
AAR_SHA = '4c766e2e74c9d33d595338c21fe3b305c73ba45d47e96a235675c33142a2ec50'
MODEL = 'sherpa-onnx-zipformer-vi-30M-int8-2026-02-09'
MODEL_SHA = 'da8b637947091829d7ee9eda23da2a4ec7caa399233a3f4e34eb719fb2ea6b9b'
MEMBERS = {'encoder.int8.onnx', 'decoder.onnx', 'joiner.int8.onnx', 'tokens.txt', 'bpe.model'}


def verified(path, sha, size):
    if path.stat().st_size != size:
        raise ValueError(f'Unexpected size for {path.name}')
    data = path.read_bytes()
    if hashlib.sha256(data).hexdigest() != sha:
        raise ValueError(f'SHA-256 mismatch for {path.name}')
    return data


def varint(data, i):
    value = 0
    for shift in range(0, 70, 7):
        byte = data[i]
        i += 1
        value |= (byte & 127) << shift
        if byte < 128:
            return value, i
    raise ValueError('Invalid protobuf varint')


def fields(data):
    i = 0
    while i < len(data):
        tag, i = varint(data, i)
        wire_type = tag & 7
        if wire_type == 0:
            value, i = varint(data, i)
        else:
            if wire_type == 2:
                length, i = varint(data, i)
            elif wire_type in (1, 5):
                length = {1: 8, 5: 4}[wire_type]
            else:
                raise ValueError('Unsupported protobuf field type')
            if i + length > len(data):
                raise ValueError('Truncated protobuf field')
            value = data[i:i + length]
            i += length
        yield tag >> 3, value


def vocabulary(model):
    rows = []
    for tag, value in fields(model):
        if tag != 1:
            continue
        piece = dict(fields(value))
        word = piece[1].decode('utf-8')
        score, = struct.unpack('<f', piece.get(2, bytes(4)))
        if not word or any(ch in word for ch in '\r\n\t') or not math.isfinite(score):
            raise ValueError('Invalid SentencePiece vocabulary entry')
        rows.append(f'{word}\t{score}\n')
    if len(rows) != 2000:
        raise ValueError('Unexpected SentencePiece vocabulary size')
    return ''.join(rows).encode('utf-8')


def prepare(archive, runtime, hotwords, app):
    import io

    model_data = verified(archive, MODEL_SHA, 26442384)
    runtime_data = verified(runtime, AAR_SHA, 52411426)
    if hotwords.stat().st_size > 65536:
        raise ValueError('Hotword file is larger than 64 KiB')
    hotword_data = hotwords.read_bytes()
    if not hotword_data.decode('utf-8').strip() or b'\x00' in hotword_data:
        raise ValueError('Supply a nonempty UTF-8 hotword list')

    assets = {}
    with tarfile.open(fileobj=io.BytesIO(model_data), mode='r:bz2') as model:
        for member in model:
            parent, sep, name = member.name.partition('/')
            if parent != MODEL or not sep or name not in MEMBERS:
                continue
            if name in assets or not member.isfile() or member.size > 32_000_000:
                raise ValueError(f'Invalid archive member: {name}')
            with model.extractfile(member) as source:
                assets[name] = source.read()
    if set(assets) != MEMBERS:
        raise ValueError('Pinned model is missing a required member')
    assets['bpe.vocab'] = vocabulary(assets['bpe.model'])
    assets['hotwords.txt'] = hotword_data
    target = app / 'src/main/assets/sherpa-vi-30m'
    outputs = {target / name: value for name, value in assets.items()}
    outputs[app / 'libs' / AAR] = runtime_data

    for path, data in outputs.items():
        if path.is_symlink() or (path.exists() and path.read_bytes() != data):
            raise ValueError(f'Will not overwrite an existing or linked input: {path.name}')
    for path, data in outputs.items():
        if not path.exists():
            path.parent.mkdir(parents=True, exist_ok=True)
            with path.open('xb') as output:
                output.write(data)
    print('Verified and provisioned 7 ASR files and the Sherpa-ONNX AAR.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model', type=Path, required=True)
    parser.add_argument('--aar', type=Path, required=True)
    parser.add_argument('--hotwords', type=Path, required=True,
                        help='Local, authorized UTF-8 Sherpa-ONNX hotword list')
    args = parser.parse_args()
    try:
        prepare(args.model, args.aar, args.hotwords, Path(__file__).resolve().parent / 'app')
    except (ValueError, OSError, tarfile.TarError, IndexError, KeyError) as exc:
        parser.exit(1, f'ASR setup failed: {exc}\n')


if __name__ == '__main__':
    main()
