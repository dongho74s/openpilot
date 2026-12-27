# Sending Dashcam Logs for Analysis

[한국어](../ko/dashcam-log-sharing.md)

## Automatic Dashcam mode after a suspected impact

While onroad, two consecutive fresh accelerometer samples with a calibrated longitudinal/lateral magnitude of **1.5g (about 14.7 m/s²)** trigger an **Impact suspected** notice, a ten-second countdown, and the existing notification sound. Gravity and mounting orientation are compensated; vertical acceleration alone does not trigger it. Valid sensor, pose, and calibration data are required. Wheel-speed-derived `aEgo` is recorded only as supporting information.

- **Touch anywhere on the screen within ten seconds to cancel.** That touch does not activate the controls underneath.
- Without a touch, the device saves **Enable openpilot OFF and reboots**. Control, including Always Lateral, stops; after reboot, Dashcam mode records without allowing engagement.
- OFF persists through subsequent ignition cycles. To restore control, park safely, enable openpilot in the device settings, and perform the requested restart.
- Recording pauses during reboot. This does not separately lock/save incident footage or upload it automatically.
- A full-screen emergency alert or an unresponsive display that prevents continued notice presentation cancels automatic switching. After cancellation, valid horizontal acceleration must remain below 10 m/s² for one second before another impact can trigger a new notice.

1.5g is an experimental threshold, not confirmation of a collision. Rough roads, mount impacts, and device drops can cause false triggers; sensor limits and short impulses can cause missed impacts. Vehicle detection rates, false triggers, display, sound, and physical reboot remain unvalidated. The notification respects existing volume and mute settings.

When you ask a Carrot support specialist to analyze abnormal behavior, use `Logs > Dashcam` in Carrot Web to find and upload the affected time range. A dashcam upload can provide vehicle-state and control-decision data in addition to the visible road video.

> [!WARNING]
> Operate Carrot Web only after parking safely. While driving, do not search for or select logs; remember the occurrence time and symptom instead.

## Record these details first

Note as much of the following as possible:

- Date and time, preferably accurate to the minute
- Observed symptom, such as unexpected deceleration, failure to start, lane departure, or an alert sound
- Conditions, including road type, approximate speed, lead vehicle, curve, merge, congestion, or signal state
- Whether it repeated and any driver intervention with the brake, accelerator, steering wheel, or buttons
- Vehicle, current branch, and commit, available from `Tools > Info`

“At about 14:32, the vehicle unexpectedly decelerated from about 80 km/h as a car merged from the right, and I disengaged with the brake” is much more useful than “It behaved strangely.”

## Bookmark while driving

When something odd happens, **tap an empty part of the driving screen three times within a second** to bookmark that moment (C3, C3X, and C4). A sound plays and `Bookmark Saved` appears. On the graph page of the C4 there is only the sound. A more urgent alert is shown first, but the bookmark is still saved. Taps on a button (such as the experimental mode button at the top right of the C3 and C3X, or those of the menu on the left) and on the settings and menu screens do not count. On the C3 and C3X a tap opens the menu on the left, so going on tapping there can press a menu button instead of bookmarking: tap the middle of the screen. On a device that does not record, nothing is saved and no notice appears. You do not need to look at the screen; tap only when it does not distract you from driving.

- It covers **5 minutes before to 1 minute after**: seven one-minute segments (qcamera and rlog), about 80 MB. A shorter drive keeps what there is. Without video of the bookmarked minute only its log goes, and the note that goes along says so.
- In `Logs > Dashcam` the bar of the drive shows a pink bookmark and an outline around those minutes. Tap the bookmark to play from that moment. `Show minute by minute` marks the segment too.
- When a bookmark has not been sent, the top of the logs page asks whether to send it. `Send log` sends those minutes right away over the connection there is, mobile data included, whatever the setting; on mobile data it says `over mobile data` next to the size. After `Don't send` it does not ask again; the mark on the bar and the logs stay. If the storage is full and this could not be saved, it shows an error and keeps showing the bookmark. It is not sent by itself meanwhile, but a restart before it is saved forgets the choice, so press `Don't send` again.
- Bookmarks made close together share minutes. After `Don't send` for one of them, the shared minutes can still go with another one.
- To send them by themselves, choose `1 On Wi-Fi` or `2 Right away` in `Settings > Recording & Camera View > Send bookmark logs` (`BookmarkUpload`). The default is `0 Ask first`. Once the minute after is saved, one segment goes at a time; without internet it continues when there is a connection. With `1` it pauses when the comma leaves Wi-Fi and goes on when it is back. A change of the setting applies at once to what goes by itself. After six failures the logs page asks.
- When the power was cut and the last segment was not closed, the others are sent, or asked about, once the next drive has begun.
- The logs of the 5 newest bookmarks not sent yet are deleted as late as possible when storage runs low. If it stays low they can still be deleted.

The logs hold video and where you drove. Read [Privacy and sharing](#privacy-and-sharing) first.

## Fastest method: send a symptom that just occurred

1. Park safely and wait for the drive to finish.
2. Open `http://device-IP:7000` in a browser.
3. Open `Logs > Dashcam`.
4. From the top-right Logs menu, select `Upload recent 5 logs`.
5. For the files, choose `Default: qcamera + rlog`. Review the file count and upload size, then confirm.
6. When it finishes, verify that the successful count equals the total and select `Copy`.
7. Send the copied result with the symptom details to the designated support specialist.

First time? Tap `Walk me through sending logs` in the Logs menu (from 2026-12-21). A bubble and a ring on the real page point at each step above, one at a time (practise with `Upload recent 2` and write ‘practice’ as the reason).

Recent-log upload selects the newest completed segments regardless of the visible sort order. `Recent 5` is recommended for a typical one-time event because it usually includes useful context before and after it.

| Selection | Appropriate use |
|---|---|
| Recent 2 | The time is certain and upload size must be minimized |
| Recent 5 | A recent one-time symptom or normal analysis request |
| Recent 10 | The exact segment is uncertain or the symptom repeated over a longer period |

## Find and send an exact range

One drive is one card, and the line on the card marks where alerts and hard braking came up (from 2026-12-24).

1. Find the drive card with the date and time of the event.
2. Tap a mark on the line (red critical, yellow warning, purple hard brake) or the play button.
3. Watch, and stop at the scene that matters. You can also drag along the line or tap the entry of that time in the list.
4. Press `Send this scene`.
5. Pick what to send, and check the size next to it and the time range below.
   - `This scene` (picked at first): the minute of the scene, the five before it and the one after it. That is 7 minutes, about 80 MB. The cause is usually before the problem, so more of what came before is sent.
   - `The whole drive`: an hour and a half is about 1 GB, so better over Wi-Fi. Pick it for a problem that kept coming back, or when you do not know when it began. It holds the whole way you drove, from start to end, so it can show where you live.
   - On a short drive, or where the earlier segments are already deleted, only what is left is sent. If `This scene` would cover the whole drive, there is nothing to pick and all of it is sent.
6. Start the upload and keep the device online until it completes. You can cancel from the progress dialog if necessary.

`Send this whole drive` is also in the `⋮` menu of the card and the player. From the player, the paused moment goes with it. To send only the segments you pick, `Show minute by minute` lists the segments with checkboxes, Select all, range selection (`1`, `1-3`, or `1, 3-5`) and `Upload selected`. `Replay` in a segment's menu shows it with recorded driving data.

A segment that is still recording or has not been finalized cannot be uploaded. `This scene` and `The whole drive` leave such segments out, send the rest, and say in the dialog how many minutes are left out. If a newly completed segment is not visible, wait briefly. While the Logs page is active, it silently checks for updates about every 10 seconds.

## Say what went wrong in the upload dialog

When the upload server is the WIP-FR default (the branch maintainer's receiver), the confirmation dialog shows a `What went wrong? (optional)` section. You may leave it empty.

- Problem buttons: press any of `Steering`, `Braking`, `Acceleration`, `Disengage / alert`, `Navdy`, `Screen`, `Other`. You can pick several; press again to unpick.
- One line: up to 300 characters, for example `braked late at low speed`.
- Problem moment: when you press `Send this scene`, or `Send this whole drive` in the `⋮` menu of the player, `Send the paused moment as when it happened` is ticked. The paused moment's clock time and its place in the clip (for example `19:48:12 (0:12 into the clip)`) are sent along. Untick it to leave it out.

The note travels with the logs to the maintainer's receiver only and appears in its upload notice. When uploading to the Carrot server or another server you set yourself, the section is not shown and nothing is sent. Do not write personal details or contact information.

## Verify the result and request analysis

If the completion screen shows the same `uploaded/total` number, all selected files were uploaded. If an entry shows `FAILED` or the successful count is lower, retry the failed segment.

The result generated by `Copy` can include device, branch, commit, and per-segment upload information.

On WIP-FR the default upload server is the branch maintainer's receiver (`https://hyuklee-server.tail815b6e.ts.net/carrot-upload`). It only accepts uploads. The segment links in the result open only on the maintainer's side, not for anyone else. The maintainer is notified automatically when an upload finishes, so there is no need to share the links.

The device sends the result report to its built-in Carrot Discord webhook only when the upload server is the Carrot server (`https://upload.shind0.synology.me`). Uploads to any other server, the WIP-FR default included, are not reported there, because that server's links cannot be opened from the Carrot channel and the report would only expose device details. If you configured your own Discord webhook, the report goes there whichever server you upload to. A Discord notification failure does not undo an already completed log upload.

If you enter another address in `Upload server` in Web Settings, logs go only to that server. A Carrot server address saved by an earlier version is moved to the WIP-FR default. To upload to the Carrot server, set the `CARROT_WEB_UPLOAD_URL` environment variable.

When requesting analysis, recheck the selected segments and add the following details:

```text
Vehicle:
Occurrence date/time:
Symptom:
Speed and road conditions:
Lead or surrounding vehicle conditions:
Driver intervention:
Number of reproductions:
Upload result: (paste the text copied from Carrot Web)
Screen recording: yes / no
```

Only one upload job can run at a time. If the browser is briefly closed and reopened while the same device-side job is still running, Carrot Web may restore its progress or result. A job ID saved by the browser is verified against the device before it is used, so an already-finished or missing job does not block a new upload by itself. A device-side upload with no activity for 30 minutes is marked failed and released so that it cannot block later uploads.

## Share a stretch of video by link

To show someone a moment from a drive, you can share a stretch of the dashcam video as one link. Whoever opens it watches in a browser, with no app or sign-in, and sees the model's path, lanes and lead car drawn over the video together with charts of the steering angle (actual, model and plan), speed, acceleration, lateral acceleration and driver torque, and the alerts and engagements.

1. Park safely with the car off (offroad) and open the drive's video in `Logs > Dashcam`.
2. Pause at the moment to share and press `Share`. The 30 s before and the 30 s after it are already chosen.
3. To shorten or move the range, choose a length (10, 20, 30 or 60 s), tap the bar, or use the 5 s buttons. It can be up to 60 s.
4. Optionally add a title and a note (200 characters). `Original quality` is on by default; turn it off to save data.
5. Press `Make link`. The progress shows the device reading the drive log, uploading, and the server cutting the video (these status lines are in Korean). Then the link appears; `Copy` it and send it. It usually takes about a minute, longer in original quality for the larger upload.

- **Original quality:** when the device kept the road camera's original video (`fcamera.hevc`), the clip is made from it. The original is kept only while the `Record RoadCam` setting (RecordRoadCam) is 1 or more, from the next drive on. Without a usable original, the clip is made from the low-quality video (`qcamera`) and the finished message says so. The original uploads about 6–13 MB per 10 s (the low-quality video is about 2 MB per one-minute segment).

- Links you made stay under `My shared clips` in the same sheet, where you can copy them again or `Delete` them. A deleted clip may still open for a few minutes.
- Sharing stops at once if the car is turned on, and does not start while driving. One share runs at a time.
- Anyone with the link can watch it. Location (GPS) and the device ID are not sent, but the video can show licence plates, signs and surroundings. Check the range before sharing.

## Include a screen recording when useful

A Carrot Web screen recording helps explain what the driver saw, including HUD, alerts, and visible UI changes.

1. Before driving, select `Record` on the Drive page.
2. Confirm that the `REC` indicator appears.
3. After parking safely, select `Record` again to stop.
4. Open `Logs > Screen Record`, play the file to confirm the symptom is visible, and download it separately if the specialist requests it.

A screen recording alone may not contain enough data to determine the control cause. For abnormal driving behavior, upload the dashcam logs from the same time first.

## Troubleshooting

| Symptom | What to check |
|---|---|
| The latest drive is missing | Confirm that the drive has completely ended, wait briefly, and check the list again. |
| Recording or incomplete-segment error | Wait for that segment to be finalized, then select it again. |
| Another upload is already running | Carrot Web rechecks the existing device-side job and restores its progress. If it is genuinely running, wait for it to finish or cancel it. A job with no activity for 30 minutes is released automatically. |
| Upload stalls or fails | Check the device's internet connection and retry only the failed segment. |
| Only some files succeeded | Read the completion result and resend the segment containing the failed item. |
| The required log is gone | Check whether `Tools > delete all logs` or storage cleanup was used. Deleted logs cannot be restored or uploaded from Carrot Web. |

Use the segment menu's `qcamera`, `rlog`, or `qlog` download only when a specialist asks for a particular original file. For a normal analysis request, use `Upload Logs` or `Upload selected`.

## Privacy and sharing

Uploaded data may include road video, location and vehicle-state logs, device identifiers, vehicle name, branch, and commit information. With the WIP-FR default it is stored on the branch maintainer's server, and a log upload creates no public viewer link. Only clips you share yourself with `Share` above get a public link. Recheck the selected time and segments before uploading. The default upload sends only `qcamera` and `rlog`; choosing `All files in selected folders` also uploads the driver-facing `dcamera`, which can show the driver's face.

On a GM car with the ESP32 board connected, `rlog` also holds every low-speed CAN signal the board hears while the ignition is on (since 2026-12-27). It is used for problems the comma cannot hear by itself, such as cluster telltales and doors. Nothing is filtered out, so **it includes the car's Wi-Fi name and password, the VIN, the location, and smart key and immobilizer signals.** Do not hand an `rlog` to anyone but the maintainer or post it in public. If you use the car's Wi-Fi and worry about the password, change it on the car's screen after sending a log. Older logs, and logs from cars without the board, do not contain it.

## Related guides

- [Carrot Web User Guide](carrot-web.md)
- [Understanding Settings](settings.md)
