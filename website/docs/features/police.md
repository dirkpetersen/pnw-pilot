# Police ahead

<p class="lead">Reports from Waze come to the driving screen. If you want, the car also eases down to the speed limit + 5 mph before it gets there.</p>

--8<-- "police.html"

## What the driver sees

- A line in the box **HAPPENING AHEAD** at the lower left: the nearest report up to 15 miles ahead, its distance, its age in minutes, and if it is on your side of the road.
- **Orange** is a confirmed report. **Amber**, lighter and more yellow, is one that is not confirmed. **Green** means that the source has no report ahead.
- At half a mile from a confirmed report, a blue banner **POLICE AHEAD** flashes for up to 15 seconds. It makes no sound: the siren is in the code, but it is switched off.
- Red text means that the source has an error. Grey text means that the device waits until you drive fast enough. The box never says "clear" when it does not know.

## How it works

The device asks a small server of this project once a minute, and only at 45 mph or more (it stops under 43). That server asks for the Waze reports, stores the answer for a short time and
gives it to all devices. No key is needed. The server has a limit for each device and a budget, because each question costs money. If you have your own key for the data source, the device can ask directly.

A report must be in front of you. It leaves the box when you are 0.3 mile past it. If it disappears from Waze, it stays for 45 minutes as "unconfirmed".

## What decides

- **Confirmed** means: younger than 10 minutes, plus 10 minutes for each thumbs up of a Waze user.
- A report that is surely for the other direction is not shown. When the direction is not known, it is shown. One report too many is better than one that is missing.
- **The slowdown** needs a confirmed report on a freeway and a known speed limit. It starts about 30 seconds before the report and ends when you have passed it.
- Your own button press wins. When you change the set speed, the slowdown for this report ends and does not come back.

## Settings and defaults

| Setting | Default | Effect |
|---|---|---|
| Auto speed reduce | Off | Off: reports are only shown. Police: slows for reports. Police + Limits: also slows for [lower speed limits](speed-limits.md). |
| Disable Location Services | off | On: no box, so no police reports, chargers or rest areas. |

## Limits

- Waze users report what they see. Many patrols are never reported, and some reports are old or in the wrong place.
- Under 45 mph no new reports come in.
- Without a connection the last reports stay, and the box says why they are not new.
- The box does not replace your eyes on the speed limit.

[All entries about police alerts](../list/police-alerts.md){ .more }
