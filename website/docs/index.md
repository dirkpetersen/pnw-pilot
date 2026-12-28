---
title: PNW Pilot
hide:
  - navigation
  - toc
---
<div class="hero">
--8<-- "hero.html"
<div class="hero-text">
<h1>It remembers the road.</h1>
<p>PNW Pilot is a build of openpilot for two electric cars, a Tesla Model S and a Ford <span class="keep">F-150</span> Lightning, and for the highways of the Pacific Northwest.</p>
<p class="hero-links"><a class="button" href="features/index.md">See the features</a> <a href="install.md">Install it</a></p>
</div>
</div>

<div class="home">

<p class="home-intro">openpilot steers, brakes and accelerates. This version also learns curves from its own drives, knows where the next charger is, and tells you about police on the way. You still watch the road: it is
driver assistance, and <a href="safety.md">you are responsible</a>.</p>

<section class="star">
<div class="star-text">
<h2><a href="features/curves.md">Curves, learned by driving them</a></h2>
<p>A map guesses how fast a curve feels. This car measures it, on every pass, and uses the result the next time. So it slows for the curve that needs it, and slows less where the map was too careful.</p>
<ul>
<li>One table for both cars, each with its own limits</li>
<li>A new table installs itself while the car is parked, after approval</li>
<li>No entry for a curve? Then the map and the camera decide</li>
</ul>
<p><a class="more" href="features/curves.md">How the curve database works</a></p>
</div>
--8<-- "curve.html"
</section>

<section class="star flip">
<div class="star-text">
<h2><a href="features/police.md">Waze reports, in time</a></h2>
<p>The nearest police report stands on the driving screen from 15 miles, with its age. Half a mile before it, a blue banner flashes.</p>
<ul>
<li>The colour says how sure the report is</li>
<li>On request the car eases to the limit + 5 mph</li>
<li>No key and no account</li>
</ul>
<p><a class="more" href="features/police.md">What counts as a sure report</a></p>
</div>
--8<-- "police.html"
</section>

<section class="star">
<div class="star-text">
<h2><a href="features/chargers.md">The next charger, with its price</a></h2>
<p>Name, power, distance, and what a kWh costs now. If a charger down the road will be cheaper when you get there, the screen tells you before you stop.</p>
<ul>
<li>Fast chargers of all networks in the USA</li>
<li>Rest areas from 50 miles, only on your side of the road</li>
<li>Works from lists on the device, also without a connection</li>
</ul>
<p><a class="more" href="features/chargers.md">Chargers and rest areas</a></p>
</div>
--8<-- "route.html"
</section>

<section class="more-road">
<h2>Further down the road</h2>
<dl>
<div class="wide-item"><dt><a href="features/jetlink.md">A bigger brain in the passenger seat</a></dt><dd>A laptop with an NVIDIA card runs comma's large driving model over USB, 20 times a second. If the cable falls out, the small model on the comma drives on. For the Lightning.</dd></div>
<div><dt><a href="features/ces.md">Experimental when needed</a></dt><dd>Calm cruise control on the open road, the driving model for lights, curves and town. It changes by itself.</dd></div>
<div><dt><a href="features/steering-only.md">Brake, and it still steers</a></dt><dd>The brake ends the speed control only. On the Lightning your old speed comes back when the road is clear.</dd></div>
<div><dt><a href="features/following.md">The distance you set on the wheel</a></dt><dd>Ford's gap button and Tesla's stalk dial set the gap. In traffic the truck can stop closer, and start by itself.</dd></div>
<div><dt><a href="features/speed-limits.md">Limits that you can keep</a></dt><dd>The sign on the screen, a softer way down when the limit drops, and Set Speed Assist for the way up.</dd></div>
<div><dt><a href="features/steering.md">Lane changes from the signal</a></dt><dd>Signal, wait less than a second, and the car goes over. The blind spot and the road edge can stop it.</dd></div>
<div><dt><a href="features/network.md">Uploads without a surprise bill</a></dt><dd>Video waits for a Wi-Fi that you chose. SSH works from anywhere through your own Tailscale network.</dd></div>
<div><dt><a href="features/driver-monitoring.md">Driver monitoring, with other rules</a></dt><dd>The times and the lockout are not those of openpilot. The page says exactly what is different.</dd></div>
</dl>
<p><a class="button button-quiet" href="list/index.md">Find any feature</a></p>
</section>

<section class="status">
<h2>Where it stands</h2>
<p>Since 28 December 2026 the development version runs on <strong>openpilot 0.11.3</strong>. It had one short drive so far: about 4 minutes in the Tesla, up to 37 mph. The Lightning did not drive with it yet. The version before it, on 0.11.1, drove both cars since the summer.</p>
<p>Almost every idea here comes from the openpilot community: comma.ai, xnor-tech, sunnypilot, BluePilot, FrogPilot, StarPilot, zoompilot and mapd. <a href="credits.md">Thank them</a>, not us.</p>
</section>

</div>
