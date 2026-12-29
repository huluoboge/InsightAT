# DJI Phantom 4 RTK, Yverdon-les-Bains (PPK)

UAV survey of a grass field in Yverdon-les-Bains flown with a DJI Phantom 4
RTK, with the raw GNSS data needed for a PPK computation: the drone's RINEX
observations and trigger log (`Timestamp.MRK`) and the RINEX observations of
the reference station YVD2 for the same hour. 25 ground points were surveyed
on the field. A second, higher flight over the same site two weeks later is
included.

## Contents

| Item | Description |
|---|---|
| `images/100_0045/*.JPG` | 97 images of flight 0045 (extract of the 333 images of the flight) |
| `images/100_0045/100_0045_Timestamp.MRK` | trigger log of flight 0045: one line per image (333 lines), GPS time, antenna to camera offset, RTK position and accuracy |
| `images/100_0045/100_0045_Rinex.obs` | RINEX 3.03 observations of the drone receiver, as written by the drone |
| `images/100_0059/*.JPG` | 14 images of flight 0059 (21.01.2020, about 100 m above ground) |
| `base/YVD2007o.20o`, `base/YVD2007o.20p` | RINEX 3.02 observations (1 s) and navigation file of the reference station YVD2, 07.01.2020, 14:00 to 15:00 GPS time |
| `gcp/coord_points.csv` | 25 surveyed ground points (`Point;E;N;H`, 1001 to 1025), LV95 (EPSG:2056) plane coordinates, heights in metres |
| `gcp/markers.xml` | Metashape marker file: 21 of the ground points with 427 image measurements on 110 of the images, plus the camera reference positions of `processed/coord_photos_NF02.csv` |
| `processed/` | derived files, see below |

111 images in total, 5472 × 3648 px. Dataset size: 1.0 GB.

### Derived files (`processed/`)

These files are computed from the raw data above. They are provided as a
reference solution, not as observations.

| Item | Description |
|---|---|
| `100_0045_Rinex.20o` | drone RINEX converted with RTKCONV 2.4.3: the first epoch of the raw file, wrongly dated 1980-01-08, is removed |
| `100_0045_Rinex.pos` | PPK trajectory of the drone antenna computed by RTKPOST 2.4.3 (kinematic, L1+L2, GPS + Galileo, combined, 20° mask, base YVD2) |
| `config_drone_2.conf` | RTKLIB configuration used for `100_0045_Rinex.pos` |
| `coord_photos_NF02.csv` | camera positions of flights 0045 (333) and 0059 (66): `image,E,N,H`, LV95, LN02 heights (NF02) |

## Sensor

DJI Phantom 4 RTK, camera FC6310R, 8.8 mm focal length, 5472 × 3648 px
(EXIF `Make=DJI`, `Model=FC6310R`), nadir gimbal (-89.9°), RTK fixed
(`RtkFlag=50`) on all images.

## Date and place

- Flight 0045: 07.01.2020, about 15:09 to 15:18 local time (images), about
  40 m above the take-off point, flight speed about 3 m/s (from the trigger positions and times). EXIF GPS
  (WGS84) centroid of the 97 images: 46.78029 N, 6.66141 E.
- Flight 0059: 21.01.2020, about 14:07 local time, about 100 m above the
  take-off point. EXIF GPS centroid: 46.78016 N, 6.66137 E.

Both flights cover the same field in Yverdon-les-Bains.

## Reference frame and ground control

- Ground points (`gcp/`): CH1903+/LV95 (EPSG:2056). The Metashape file
  gives them a standard deviation of 2 cm.
- Camera positions (`processed/coord_photos_NF02.csv`, `markers.xml`):
  LV95 with LN02 heights (NF02).
- `Timestamp.MRK` and `.pos`: WGS84 / ETRS89 latitude, longitude and
  ellipsoidal height.

### Reference station YVD2

YVD2 is a permanent GNSS station of HEIG-VD in Yverdon-les-Bains (Leica
GR25 receiver, LEIAR10 antenna). Its coordinates refer to the **antenna
phase centre**: do not apply an antenna correction (ARP height or phase
centre offset) to the base in the PPK computation, otherwise the heights
are corrected twice. The provided RTKLIB configuration reads the base
position from the RINEX header with zero antenna deltas.

## Privacy

Nadir images over fields, a farm track and a car park. Flight 0045 (about
1.1 cm/px) shows a group of people with survey tripods and many parked cars;
a car is also visible in flight 0059, from about 100 m. People are seen from
above, with heads about 10 to 20 px wide: no face or licence plate was found
legible. Do not use these images to identify people.

## Licence and citation

CC BY 4.0.

> HEIG-VD, Geomatics group (2026). DJI Phantom 4 RTK, Yverdon-les-Bains (PPK).
> Hugging Face, https://huggingface.co/datasets/heig-vd-geo/scop-datasets
