# The cars around, found in the road camera's picture

`hud_cars.py` looks for cars, trucks, motorcycles, bicycles and people in every third picture of the road camera, and
`openpilot/selfdrive/carrot/road_marks/cars.py` says where on the road they are. The HLV and custom clusters (`ClusterHudDisplayMode` 5 and 3)
and the web page's HLV and pretty modes draw those that the car's own sensors do not tell of. It is for display only.

## The network

YOLOX-tiny of Megvii, https://github.com/Megvii-BaseDetection/YOLOX, release 0.1.1rc0, `yolox_tiny.onnx`
(sha256 `427cc366d34e27ff7a03e2899b5e3671425c262ea2291f88bb942bc1cc70b0f7`), trained on COCO, under the Apache License 2.0 (`LICENSE`).
`make_engine.py` is all that was changed: the picture's size and colours, the kinds it tells of, and weights in half precision.

`yolox_tiny.trt10.3.0.engine` was built from it with TensorRT 10.3.0, the one of L4T 36.4, on an Orin NX 8 GB. With another TensorRT nothing is
looked for, and the rest goes on. It has not been loaded on an Orin Nano yet, which has the same chip (T234, 1024 cores).

A Jetson does not build it by itself: that took 90 s and 1.7 GB, and beside the driving model slowed it from 26.4 to 32.7 ms, 54 at worst.

## What it takes (2026-12-28)

Orin NX 8 GB in MAXN_SUPER; the driving model (Springbok NOO v8) asked 20 times a second by a parked comma four over the real USB link, the
HLV cluster at 30 pictures a second with its map, the finder of road marks, and a real drive's recording. "As a Nano" is the same Jetson at
the clocks of an Orin Nano Super (GPU 1020 MHz, CPU 1.728 GHz). 440 pictures each, in ms; p99 is what 1 in 100 exceeds:

| driving model | on the Jetson: mean | p99 | max | with the way there and back: mean | p99 | max |
|---|---|---|---|---|---|---|
| NX, with this | 28.6 | 33.8 | 41.2 | 35.2 | 43.7 | 49.1 |
| as a Nano, without | 31.0 | 33.3 | 35.4 | 37.9 | 42.9 | 46.7 |
| as a Nano, with it | 31.3 | 37.2 | 44.0 | 38.2 | 44.9 | 51.7 |

More than 50 ms there and back costs the driving model a picture. A look takes 12 ms on the NX and 13 ms as a Nano, up to 17 while the cluster
draws. The two must not be at it at once, so a look begins when the driving model has just finished a picture (`Rest`), which it tells by how
often that thread of `jetlink-server` has been woken up. As a Nano that leaves some 17 ms until the next picture, and the end of a look still
reaches into it now and then. It needs 400 MB. Not tried: a real Orin Nano.

## How well it does

Three recorded minutes of a Traverse with a comma four against its front radar: distances come out up to 2 % too short, and scatter by 4 % at
10 to 20 m, 6 % at 20 to 55 m and 10 % at 55 to 90 m; sideways by 0.2 to 0.6 m; speeds by 1 to 3 m/s. Bollards and the ends of guard rails
look like people to it, and `cars.py` sorts most of them out by their size. It sees only what the road camera sees: on a comma 3X, whose
picture is narrower, a car in the next lane from about 8 m ahead. Not tried: a comma 3X's own pictures, a drive with it, heavy rain.
