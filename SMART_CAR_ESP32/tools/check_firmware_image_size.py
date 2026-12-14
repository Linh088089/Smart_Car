"""Check the encoded ESP image against the active app partition."""

Import("env")

import os


REQUIRED_RESERVE_BYTES = 16 * 1024


def check_encoded_image(target, source, env):
    image_path = str(target[0])
    if not os.path.isfile(image_path):
        raise RuntimeError("ESP32 firmware image was not produced: %s" % image_path)

    image_size = os.path.getsize(image_path)
    app_limit = int(env.BoardConfig().get("upload.maximum_size", 0))
    if app_limit <= 0:
        raise RuntimeError("PlatformIO did not resolve an app partition size")

    reserve = app_limit - image_size
    print("ESP image: %d / %d bytes; reserve: %d bytes (required: %d)" %
          (image_size, app_limit, reserve, REQUIRED_RESERVE_BYTES))
    if reserve < REQUIRED_RESERVE_BYTES:
        raise RuntimeError(
            "Encoded firmware image does not fit with the required reserve; "
            "do not flash this artifact"
        )


env.AddPostAction("$BUILD_DIR/${PROGNAME}.bin", check_encoded_image)
