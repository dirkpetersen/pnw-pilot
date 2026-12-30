# Network and uploads

<p class="lead">The comma sits in a moving car with an LTE card that costs money. These rules decide which network it takes, what it sends, and where.</p>

## Which network it takes

All saved networks in range are ranked. The cheapest one wins:

1. Wi-Fi that is marked as unmetered
2. Wi-Fi with unknown cost
3. Wi-Fi that is marked as metered
4. LTE, with the comma's own hotspot for the passengers

Between equal networks the one in your list of preferred networks wins. A network that you tap by hand stays. The comma searches for a preferred network only within 250 m of the place where it belongs, because each
search disturbs the hotspot.

It can also accept the terms page of a known guest Wi-Fi, and log in again when the session ends. After a block by the LTE carrier it waits longer and longer before it dials again.

## What it sends, and when

**Your drives are uploaded by default**, with road video and GPS position. This is so on every installation and in every channel. To stop it, turn on **Disable Uploads** (**Settings**, **Toggles**): then drives, videos and
logs stay on the comma, and the oldest are deleted when the disk is full. The row says if uploads are on, if the server refused the device, and how many files wait. The switch is only in the channel `3devpnw`. In the
older channels, choose *Offline* in **Network**, **Connect Backend** and restart.

| Data | When |
|---|---|
| Small device logs, some with your position | On any network. On a paid link at most 50 MB per day. |
| Drive logs and small video | Only on a Wi-Fi in your list of **preferred networks** that is not marked as metered, driving or parked |
| Full logs with your position, then HD road video | The same, after the small files |
| System log of the device | On the same Wi-Fi, but to the connect service: with *PNW* that is comma, not the server of this project |
| Cabin video | Never by itself |

A file counts as sent only when the server says so. When the network is lost, a running upload stops within about a second. If the disk is full, files that were sent go first. If a drive must be deleted before its upload, the
home screen says so.

**In Park nothing is recorded.** An electric car that charges is "on" for hours and would fill the disk, with about 750 MB each hour.

## Where the data goes

!!! warning "The default server belongs to the owner of this project"
    On the page Network, **Connect Backend** is *PNW* by default. That is the private server of the owner of this fork. Your drives go there by default, and he can see them.

    The server accepts only devices that the owner has enrolled. It refuses all others before any file is sent: their drives stay on the comma, and the row Disable Uploads says "server refused". The comma asks again every
    few minutes, and each question has the device number, the name of a file and the address in the local network. If your device is not enrolled, turn on Disable Uploads or choose another server.

| Choice | Effect |
|---|---|
| PNW | The owner's own server |
| Konik | The community server of Konik |
| Custom | Your own server, with an `https` address |
| Offline | No drives leave the device |

A change works after a restart. The device keeps one identity for each server, so you can go back without a new pairing.

## SSH from anywhere

The comma can join your own [Tailscale](https://tailscale.com) network. Then you reach it by SSH from anywhere, also behind LTE or a guest Wi-Fi. It makes only outgoing connections, and your SSH keys still decide who
can log in.

It is on by default, but does nothing until you put your own Tailscale key on the device. The program is a fixed version, checked before use, and never downloaded while driving.

## Settings and defaults

| Setting | Default | Effect |
|---|---|---|
| Disable Uploads | off | On: no drive, video or log is uploaded. |
| Connect Backend | PNW | See above. |
| Priority Networks, Add Network Here | empty | Your preferred networks. Without one, no drive is uploaded. |
| Defer HD Video Upload | off | On: HD video stays on the device for now. |
| Enable Tethering | off | On: the hotspot stays on, also after a restart. |
| Cellular Metered | on | LTE counts as a paid link. |
| Disable Remote SSH (Tailscale) | off | On: Tailscale is stopped. |

## What works without uploads

With Disable Uploads on, the comma still talks to servers, because the functions need it:

- The registration, once (serial number, modem number, public key): with *PNW* it goes to comma, with *Konik* and *Custom* to that server.
- The server of Connect Backend: the state of the pairing, and the check for a new curve table.
- The connect service, for the live connection. A person who has paired the device can still ask for its state, a clip or the live camera.
- The police server gets the position while you drive at 45 mph or more, see [Police alerts](police.md). **Disable Location Services** stops it.
- Updates, maps and charger prices are downloads.

*Offline* in Connect Backend stops the first three.

## Limits

- Maps and software updates come over any connection, LTE too. The map of a whole state can be more than 100 MB.
- An upload needs a comma that has power. In a car that is off, that ends soon.

[Wi-Fi, LTE and remote access](../list/wi-fi-lte-and-remote-access.md){ .more } [Uploads and recording](../list/uploads-and-recording.md){ .more }
