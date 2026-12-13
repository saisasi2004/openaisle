"""Generate real ArUco marker textures and the textured quad they map onto.

Textures are produced with OpenCV's ArUco module so that the same detector
used at run time can decode them. Each PNG includes a white quiet zone one
module wide around the marker. Every texture is decoded back after writing;
generation fails if any marker does not round-trip to its own ID.
"""

from __future__ import annotations

from pathlib import Path

QUIET_ZONE_MODULES = 1
PIXELS_PER_MODULE = 24


def _cv2():
    try:
        import cv2  # noqa: PLC0415 - optional heavy dependency
    except ImportError as error:  # pragma: no cover - depends on host
        raise RuntimeError("OpenCV with the ArUco module is required to generate marker textures "
                           "(install python3-opencv or opencv-contrib-python)") from error
    if not hasattr(cv2, "aruco"):
        raise RuntimeError("This OpenCV build has no aruco module; install opencv-contrib-python")
    return cv2


def dictionary(name: str):
    cv2 = _cv2()
    return cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, name))


def marker_bits(name: str) -> int:
    return dictionary(name).markerSize


def render_marker(name: str, marker_id: int):
    """Return a grayscale image of ``marker_id`` with a white quiet zone."""
    cv2 = _cv2()
    import numpy as np  # noqa: PLC0415

    aruco_dict = dictionary(name)
    modules = aruco_dict.markerSize + 2
    side = modules * PIXELS_PER_MODULE
    if hasattr(cv2.aruco, "generateImageMarker"):
        image = cv2.aruco.generateImageMarker(aruco_dict, marker_id, side, borderBits=1)
    else:
        image = cv2.aruco.drawMarker(aruco_dict, marker_id, side, borderBits=1)
    pad = QUIET_ZONE_MODULES * PIXELS_PER_MODULE
    return np.pad(image, pad, constant_values=255)


def detect(image, name: str) -> list[int]:
    """Detect marker IDs in a grayscale image (supports old and new OpenCV APIs)."""
    cv2 = _cv2()
    aruco_dict = dictionary(name)
    if hasattr(cv2.aruco, "ArucoDetector"):
        detector = cv2.aruco.ArucoDetector(aruco_dict, cv2.aruco.DetectorParameters())
        _, ids, _ = detector.detectMarkers(image)
    else:
        _, ids, _ = cv2.aruco.detectMarkers(image, aruco_dict, parameters=cv2.aruco.DetectorParameters_create())
    return [] if ids is None else sorted(int(value) for value in ids.flatten())


def physical_panel_size(marker_size_m: float, name: str) -> float:
    """Printed panel edge length including the quiet zone."""
    bits = marker_bits(name) + 2
    return marker_size_m * (bits + 2 * QUIET_ZONE_MODULES) / bits


def write_textures(manifest: dict, folder: Path) -> list[str]:
    """Write one PNG per marker into ``folder`` and verify each decodes."""
    cv2 = _cv2()
    name = manifest["aruco"]["dictionary"]
    folder.mkdir(parents=True, exist_ok=True)
    written = []
    failures = []
    for marker in manifest["markers"]:
        image = render_marker(name, marker["id"])
        if detect(image, name) != [marker["id"]]:
            failures.append(marker["id"])
        path = folder / f"aruco_{marker['id']}.png"
        cv2.imwrite(str(path), image)
        written.append(path.name)
    if failures:
        raise RuntimeError(f"ArUco textures failed to decode for IDs {failures[:10]}")
    return written


QUAD_OBJ = """# Unit marker quad facing +X with explicit UVs. Seen from +X, +Y is to the
# right and +Z is up, so u runs along +Y and v along +Z.
mtllib marker_quad.mtl
o marker_quad
v 0 -0.5 -0.5
v 0 0.5 -0.5
v 0 0.5 0.5
v 0 -0.5 0.5
vt 0 0
vt 1 0
vt 1 1
vt 0 1
vn 1 0 0
usemtl marker
f 1/1/1 2/2/1 3/3/1
f 1/1/1 3/3/1 4/4/1
"""

QUAD_MTL = """newmtl marker
Ka 1 1 1
Kd 1 1 1
"""


def write_quad(folder: Path) -> None:
    folder.mkdir(parents=True, exist_ok=True)
    (folder / "marker_quad.obj").write_text(QUAD_OBJ, encoding="utf-8")
    (folder / "marker_quad.mtl").write_text(QUAD_MTL, encoding="utf-8")
