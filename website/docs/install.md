# Install

<p class="lead">You need a comma 3X and the two cars. Read this page to the end before you start: this is one person's daily build, not a product.</p>

!!! warning "Is this the right version for you?"
    **PNW Pilot only makes sense if you own both a Ford F-150 Lightning and an older Tesla Model S (Raven, hardware 3).** It is made and tested for one comma 3X that moves between these two cars. In all other cases, use the project that supports your car:

    - **You have a Tesla:** go to [xnor](https://github.com/xnor-tech/openpilot). Get your software and your support there.
    - **You have a Ford:** go to [BluePilot](https://docs.bluepilot.dev). Get your software and your support there.

## Which channel?

A channel is a branch of the repository. The device follows it and loads updates by itself.

| Channel | What it is | For whom |
|---|---|---|
| `3testpnw` | The channel for other people. openpilot 0.11.1, last changed on 2026-12-19. | **Start here.** |
| `3pnw` | Planned as the stable release, also 0.11.1. It was last changed on 2026-07-20, so most features on this website are not in it. | If you want what is oldest |
| `3devpnw` | The owner's daily development channel, since 2026-12-28 on openpilot 0.11.3. It changes every day and can break every day. | Not recommended |
| `2devpnw` | The old 0.11.1 development version, frozen as a way back. | Nobody else |

**This website describes `3devpnw`.** The other channels have less.

## Steps

1. On the comma 3X, do a factory reset (**Settings**, **Device**, **Reset**) or start a new device. The setup begins.
2. Connect the device to Wi-Fi.
3. When it asks for the software, choose **Custom Software** and enter:

    ```
    installer.comma.ai/dirkpetersen/3testpnw
    ```

4. Confirm. The device loads the software and restarts.

To use another channel, put its name at the end of the address.

## Right after the installation

1. **Decide about uploads. They are on by default.** Your drives, **including road video and GPS position**, are uploaded to the server of this project, which is the private server of its owner. He can see them. Small device logs
    go over any network. Drives go over a Wi-Fi in your list of preferred networks; the older channels, also `3testpnw`, use every Wi-Fi that is not marked as metered.
    - **To switch it off in `3devpnw`:** turn on **Disable Uploads** (**Settings**, **Toggles**). It works at once.
    - **To switch it off in all other channels, also `3testpnw`:** they do not have this switch. Choose *Offline* in **Network**, **Connect Backend**, then restart.
    - **To use another server:** choose *Konik* or your own server in **Connect Backend**, then restart.

    The server accepts only devices that the project owner has enrolled. It refuses the files of all other devices, and these stay on the comma. The page [Network and uploads](features/network.md) says what is sent.
2. **Look through the [settings](settings.md).** Many features run by default, and each has a switch to stop it.
3. **Drive the first miles on a quiet road in daylight.** The camera calibrates first.

## What you do not get

- The [curve table](features/curves.md) of the owner is private; the website shows only a few highway examples from it. Your car uses the map and the camera.
- There is no support. The [repository](https://github.com/dirkpetersen/pnw-pilot) has the code and the documents.

## Go back to openpilot

Choose **Uninstall** on the page **Software**, or do a factory reset, and enter `openpilot.comma.ai` as the software.
