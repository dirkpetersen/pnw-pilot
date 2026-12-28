# Chargers and rest areas

<p class="lead">Both cars are electric. The screen shows the next fast charger with its price, and the next rest area on your side of the highway.</p>

--8<-- "route.html"

## What the driver sees

Two lines in the box **HAPPENING AHEAD** at the lower left of the driving screen:

- **The next fast charger**: name, power in kW, distance and compass direction, of any network. On a freeway it is within 1 mile of the road and up to 6 miles ahead. In town all within 3 miles count.
- **The next rest area** in your direction. On a listed highway it shows from 50 miles, on other roads from 15.

With known prices, the charger line has the price per kWh now and says when it changes, for example `$0.41 ($0.25 in 40m)`.

On I-5 a green box **CHEAPER CHARGING AHEAD** comes for 15 seconds when it is worth to wait: a charger in the next 60 minutes of driving will be at least $0.05 per kWh cheaper when you
get there, or after a wait of up to 20 minutes. It also lists the three cheapest chargers on the way.

In the Tesla the charger line changes every 4 seconds between the next Supercharger and the next charger of another network.

## How it works

- **Chargers** are a list on the device: 1835 fast charging places in the USA, made from the AFDC data of the US government in November 2026.
- **Rest areas** are a list too, for I-5, I-90, I-82, US 12 and US 95, from OpenStreetMap. A rest area that is on one side of I-5 shows only in that direction.
- **Prices** are a small public price list that the owner keeps for the route between Seattle and Oregon. The device loads it once a day. After 48 hours without a new list, the line says how old it is.
- **Direction** comes from the last miles that you drove. A bend in the road does not change it, a U-turn does.

The lines work without a connection. Only new prices need one.

## What decides

The box only shows. It never steers and never changes the speed. A red speed limit warning, the police banner and every openpilot alert go before the green price box.

## Settings and defaults

| Setting | Default | Effect |
|---|---|---|
| Disable Location Services | off | On: the whole box is gone, with police reports too. |
| Disable Charger Prices | off | On: no prices and no green box. |
| Display slow Level 2 chargers | off | On: slow chargers show too. A slow one stays hidden when a fast one is within 5 miles of it. |

## Limits

- The box does not know if a charger works or is free.
- Prices exist only for chargers in the price list. Prices for Tesla chargers are member prices.
- Outside the USA there are no chargers in the list. Rest areas exist only for the five highways above.

[All entries about chargers and rest areas](../list/chargers-and-rest-areas.md){ .more }
