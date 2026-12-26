# Parallax V4.3

A small network that asks for the acceleration and the curvature of now, from the features of the driving model (commaai's
experimental driving head). Here it runs on the comma beside a Jetson that computes the driving model, and drives when the setting
`ParallaxDrive` is on (default off). What the driver has to know is in `docs/user/*/cruise-gap.md`.

## Where it comes from

`commaai/openpilot`, branch `parallax`, commit `2a3ccf1861e79f019ecfb0ba2353fd8daf31e390`, MIT (the notice is at the end). The driving
weights (`heads/`, sha256 `4e49f4939dae…`) are those of V4.2.25: what is new in V4.3 is Reality View, a picture for the screen that does
not drive and is not here. The rules for the wheel are those of `ajouatom/openpilot` 7c927b5a0c (`controls/lib/parallax_steering.py`).

| here | from |
|---|---|
| `context/`, `heads/`, `audio.py`, `mapinput.py`, `navinput.py`, `vision/{side,cabin,taps}.py` | as they are (`heads/head.py`: one import) |
| `runner.py` | without the plan view and the stop of the plan head. `begin(history_only=True)` keeps the history without a forecast |
| `vision/sidenet.py` | the NumPy nets only. `views.py` has them on the GPU, checked against NumPy when it builds them |
| `drive.py`, `link.py`, `views.py` | written here |
| `tests/` | theirs without what is not here, and `test_drive.py`, `test_views.py` |

## How a frame goes

1. modeld gives `ParallaxDrive.observe()` the pair of pictures, the car's state and the calibration.
2. `JoiningModel.run()` sends the pictures to the Jetson with `WANT_HIDDEN`: only this frame's reply brings the features (64 KB more).
3. `begin()` makes the forecast while the Jetson computes. The head reads the features of the frame **before**, so it waits for nothing.
4. The reply is kept for the next `begin()`. `write()` puts the forecast into `modelV2.action.parallax*`.
5. `controls/lib/parallax.py` says whether it drives: the planner takes the lower acceleration of its own plan and Parallax, controlsd its
   curvature. The usual limits come after both.

`views.py` is a process of its own on the small cores and the GPU: the wide picture and the car's windows in the driver camera, for the head's
next frame. It builds its two programs once per tinygrad and weights (two minutes on a parked comma, `/data/parallax-views`). Without it, or when it is late,
the head goes on as it was trained for missing pictures.

It needs the outputs of `Springbok NOO v8`. The head has a map input that needs a map of commaai's; it is left out, so it does not know the
route. NOO v8 steers the turns, exits and forks of the route (`drive.py`, `_route_turn`).

## Limits, from commaai's notes

It does not stop for pedestrians, may turn by itself or cross the left line on back roads, takes roundabouts wrongly and runs wide in fast bends.

## Notice

> Copyright (c) 2018, Comma.ai, Inc.
>
> Permission is hereby granted, free of charge, to any person obtaining a copy of this software and associated documentation files (the "Software"), to deal in the Software without restriction, including without limitation the rights to use, copy, modify, merge, publish, distribute, sublicense, and/or sell copies of the Software, and to permit persons to whom the Software is furnished to do so, subject to the following conditions:
>
> The above copyright notice and this permission notice shall be included in all copies or substantial portions of the Software.
>
> THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
