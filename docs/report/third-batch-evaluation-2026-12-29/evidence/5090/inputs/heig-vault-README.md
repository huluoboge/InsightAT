# Low-cost stereo rig, masonry vault

Time series of 59 synchronised image pairs taken by a fixed low-cost
stereo rig (two industrial monochrome cameras driven by Raspberry Pi
computers, software trigger over the network) observing a masonry vault in
a laboratory during a slow loading test. The vault carries coded
Metashape targets; 8 of them have coordinates in a local frame. The
original Metashape project (Dynamic Scene 4D mode, targets tracked on all
pairs) is included.

## Contents

| Item | Description |
|---|---|
| `images/cam_0/Cam_0_NNNN.jpg` | 59 images, camera 0 (right camera), 2448 × 2048 px, 8-bit grayscale |
| `images/cam_1/Cam_1_NNNN.jpg` | 59 images, camera 1 (left camera), same pair numbers |
| `gcp/gcp_local.txt` | 9 points in the local frame: `Name;Y;X;H`, in metres (`;` separator, Windows line endings; note the column order, Y before X) |
| `_ms/proj.psx`, `_ms/proj.files/` | Metashape project (3 MB): 1 chunk, 59 frames, 11 markers tracked on all frames, tie points |

Pair numbers run from `0100` to `6300` by steps of 100; `1000`, `2000`,
`5900`, `6100` are missing. Images with the same number form a pair. The
time interval between pairs is not recorded. Dataset size: 122 MB.

## Sensor

Two identical industrial monochrome cameras from The Imaging Source,
2448 × 2048 px, same lens model, each connected by USB to a Raspberry Pi.
A PC publishes a trigger message (ZeroMQ PUB/SUB) and each Raspberry Pi
triggers its camera and sends the image back to the PC: a software
trigger, adequate for a slowly deforming object. The images carry no EXIF
metadata.

Rig geometry from the Metashape project: base about 1.46 m, convergence
about 22° between the optical axes, object distance 3.0 to 4.8 m. The
project uses one common calibration for both cameras (Agisoft model,
f = 3640 px).

## Date and place

December 2021 (file dates 12.12.2021), indoor laboratory test.

## Reference frame and ground control

Local frame of the laboratory, in metres, no georeferencing.

`gcp/gcp_local.txt` lists 9 points. In the Metashape project the markers
are named `target N` and 8 of them have reference coordinates
(targets 5, 15, 19, 20, 24, 25, 29, 30), with X and Y taken from the X and
Y columns of the file. `point 9` of the file has no reference in the
project (marker `target 9` is unreferenced). Targets 4, 9 and 14, at the
top of the vault, have no coordinates and can be used as check or
monitoring points.

## Metashape project

Project `_ms/proj.psx` / `_ms/proj.files/` (Metashape 2.2, Dynamic Scene
4D), 1 chunk:
- 2 cameras (`Cam_0_0100`, `Cam_1_0100`) and 59 frames, one per pair;
- 1 sensor (common calibration, adjusted), local coordinates (m);
- 11 markers detected on the first pair and tracked on all frames,
  8 with reference coordinates;
- tie points (726 on the first frame).

Image paths in the project point to `images/cam_0/` and `images/cam_1/`:
the project opens as is.

## Privacy

People standing in the background are masked with opaque black areas, in
the images of both cameras and in the Metashape project thumbnails. The
vault, the targets and their image measurements are not covered. In two
images (camera 1, 3300 and 5000) the mask also covers the left edge of the
concrete base. About 1.5 % of the tie point projections stored in the
project fall in the masked areas.

## Licence and citation

CC BY 4.0.

> HEIG-VD, Geomatics group (2026). Low-cost stereo rig, masonry vault.
> Hugging Face, https://huggingface.co/datasets/heig-vd-geo/scop-datasets
