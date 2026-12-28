# Driver monitoring

<p class="lead">The cabin camera checks that you look at the road. PNW Pilot uses its own rules here, and they are not the rules of openpilot 0.11.3. This page says what is different.</p>

!!! warning "Longer times are not more freedom"
    A longer time only means that the alert comes later. It does not mean that it is all right to look away for so long. You are responsible for the car in every second.

## The times

| Setting | Looking away | Phone | Where |
|---|---|---|---|
| **Default** | Alerts at 3, 5 and 11 s | the same | everywhere |
| **Highway** | Red alert at 30 s | 60 s | Only on a freeway, or on a one-way road with two lanes or more, and for 90 s after it. Everywhere else: Default. |
| **Relaxed** | Red alert at 60 s | 120 s | Everywhere. The row does not show it: the owner must unlock it on the device. |

A file on the device can set other times for Highway and Relaxed, from 10 seconds to 4 hours. Without the file, or with a bad value in it, the times above count.

When the camera cannot see your face, the alerts change to touching the wheel, at 15, 24 and 30 s.

## What is different from openpilot 0.11.3

| | PNW Pilot | openpilot 0.11.3 |
|---|---|---|
| Rules and camera model | The ones that this project used on 0.11.1 | A newer camera model and new rules |
| Alerts for looking away (Default) | 3, 5 and 11 s | 5, 8 and 13 s |
| Alerts for wheel touch | 15, 24 and 30 s | 5, 15 and 25 s |
| Camera not sure, for example in low sun | 30 s, then wheel touch | 10 s, then wheel touch |
| Red alert without a reaction | The car slows down at once | The car slows down 5 s later |
| Lockout | After 10 red alerts, or 30 s of red alerts in total. It ends when the car is switched off and on. | After 2 red alerts, or 1 without a reaction. It lasts 1 minute the first time, then 5, 15 and 30. |
| No alerts | At standstill | Under 2.8 m/s |

Two more rules are ours: 2 seconds of looking at the road clear an orange or red alert, and when the camera loses your face there are 30 seconds before the alerts change to wheel touch.

"The car slows down" needs openpilot speed control.

!!! note "comma does not want these numbers changed"
    The source of openpilot asks makers of forks to keep comma's numbers, and says that forks which weaken them lose access to comma's servers, together with their users. PNW Pilot does not use
    those servers by default.

## Sleep

Closed eyes have their own counter, with strict times in every setting: 3, 5 and 11 seconds. After 15 sleep alerts openpilot stays locked until the car is switched off and on.

**It is not proven that the camera model of this version sees a sleeping driver.** Do not rely on it.

## Settings and defaults

| Setting | Default | Effect |
|---|---|---|
| Driver Monitoring | Default | Default or Highway. |
| Disable Sleep Detection | off | On: sleep is only written to the log. |
| Always-On Driver Monitoring | off | On: it also watches while openpilot is off. |

[All entries about driver monitoring](../list/driver-monitoring.md){ .more }
