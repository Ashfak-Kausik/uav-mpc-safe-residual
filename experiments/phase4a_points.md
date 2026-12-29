# Phase 4A: every point

Written by `phase4a_tables.py`. Explanations and conclusions: `phase4a_results.md`.

- **Plain**: interior RMS of position minus plan. **Paired**: RMS of the path with the fault minus the path without it. Interior: without the first 1.5 s and the last 1 s.
- **/ floor**: the error divided by the no-fault floor of that flight (line 0.0012, circle 0.019, figure-8 0.065 mm). Hover has no floor (0), so no ratio.
- **Active limits**: periods with an active row anywhere in the horizon, by type, out of the periods flown.
- **Ceiling room**: smallest distance of a commanded rotor thrust to the ceiling; 48.9 mN at hover.
- **0.5 ms**: the paired error, or the time of loss, with the half plant step.
- Unstable points start from the 1 mm offset and have no paired error: the no-fault flight has no such offset.


## Stable points

| Flight | Fault | Plain (mm) | / floor | Paired (mm) | / floor | Mean z (mm) | Largest tilt (°) | Active limits (periods) | Ceiling room (mN) | Delay margin left (ms) | Paired, 0.5 ms |
|---|---|---|---|---|---|---|---|---|---|---|---|
| hover | no fault | 0.0000 | – | 0.0000 | – | +0.00 | 0.0 | none | 48.9 | 23.02 | 0.0000 |
| line | no fault | 0.0012 | 1.0 | 0.0000 | 0.0 | +0.00 | 12.6 | none | 45.8 | 23.02 | 0.0000 |
| circle | no fault | 0.0189 | 1.0 | 0.0000 | 0.0 | -0.00 | 15.8 | none | 45.4 | 23.02 | 0.0000 |
| figure8 | no fault | 0.0649 | 1.0 | 0.0000 | 0.0 | -0.00 | 19.0 | none | 42.5 | 23.02 | 0.0000 |
| hover | mass x0.8 | 105.0 | – | 105.0 | – | +105.04 | 0.0 | none | 48.9 | 23.02 | 105.0 |
| hover | mass x0.9 | 52.5 | – | 52.5 | – | +52.53 | 0.0 | none | 48.9 | 23.02 | 52.5 |
| hover | mass x1.1 | 52.5 | – | 52.5 | – | -52.54 | 0.0 | none | 39.6 | 23.02 | 52.5 |
| hover | mass x1.2 | 105.1 | – | 105.1 | – | -105.09 | 0.0 | none | 30.3 | 23.02 | 105.1 |
| hover | mass x1.3 | 157.6 | – | 157.6 | – | -157.63 | 0.0 | none | 21.0 | 23.02 | 157.6 |
| hover | drag x1 | 0.0000 | – | 0.0000 | – | +0.00 | 0.0 | none | 48.9 | 22.99 | 0.0000 |
| hover | drag x2 | 0.0000 | – | 0.0000 | – | +0.00 | 0.0 | none | 48.9 | 22.96 | 0.0000 |
| hover | drag x4 | 0.0000 | – | 0.0000 | – | +0.00 | 0.0 | none | 48.9 | 22.90 | 0.0000 |
| hover | drag x8 | 0.0000 | – | 0.0000 | – | +0.00 | 0.0 | none | 48.9 | 22.78 | 0.0000 |
| hover | drag x16 | 0.0000 | – | 0.0000 | – | +0.00 | 0.0 | none | 48.9 | 22.54 | 0.0000 |
| hover | lag x0.3 | 0.0000 | – | 0.0000 | – | +0.00 | 0.0 | none | 48.9 | 4.50 | 0.0000 |
| hover | lag x0.5 | 0.0000 | – | 0.0000 | – | +0.00 | 0.0 | none | 48.9 | 13.50 | 0.0000 |
| hover | lag x0.7 | 0.0000 | – | 0.0000 | – | +0.00 | 0.0 | none | 48.9 | 19.20 | 0.0000 |
| hover | lag x1.3 | 0.0000 | – | 0.0000 | – | +0.00 | 0.0 | none | 48.9 | 23.26 | 0.0000 |
| hover | lag x1.5 | 0.0000 | – | 0.0000 | – | +0.00 | 0.0 | none | 48.9 | 22.14 | 0.0000 |
| hover | lag x2 | 0.0000 | – | 0.0000 | – | +0.00 | 0.0 | none | 48.9 | 15.82 | 0.0000 |
| hover | delay 5 ms | 0.0000 | – | 0.0000 | – | +0.00 | 0.0 | none | 48.9 | 18.02 | 0.0000 |
| hover | delay 10 ms | 0.0000 | – | 0.0000 | – | +0.00 | 0.0 | none | 48.9 | 13.02 | 0.0000 |
| hover | delay 15 ms | 0.0000 | – | 0.0000 | – | +0.00 | 0.0 | none | 48.9 | 8.02 | 0.0000 |
| hover | delay 20 ms | 0.0000 | – | 0.0000 | – | +0.00 | 0.0 | none | 48.9 | 3.02 | 0.0000 |
| hover | lag x0.5 (speed form) | 0.0000 | – | 0.0000 | – | +0.00 | 0.0 | none | 48.9 | 13.50 | 0.0000 |
| hover | lag x1 (speed form) | 0.0000 | – | 0.0000 | – | +0.00 | 0.0 | none | 48.9 | 23.02 | 0.0000 |
| hover | lag x1.5 (speed form) | 0.0000 | – | 0.0000 | – | +0.00 | 0.0 | none | 48.9 | 22.14 | 0.0000 |
| hover | lag x2 (speed form) | 0.0000 | – | 0.0000 | – | +0.00 | 0.0 | none | 48.9 | 15.82 | 0.0000 |
| line | mass x0.8 | 105.1 | 87545.9 | 105.1 | 87545.7 | +105.06 | 13.0 | none | 47.4 | 23.02 | 105.1 |
| line | mass x0.9 | 52.5 | 43778.3 | 52.5 | 43778.1 | +52.53 | 12.8 | none | 47.4 | 23.02 | 52.5 |
| line | mass x1.1 | 52.5 | 43783.0 | 52.5 | 43783.1 | -52.54 | 12.5 | none | 36.6 | 23.02 | 52.5 |
| line | mass x1.2 | 105.1 | 87564.9 | 105.1 | 87565.1 | -105.08 | 12.4 | none | 27.1 | 23.02 | 105.1 |
| line | mass x1.3 | 157.6 | 131340.9 | 157.6 | 131341.1 | -157.61 | 12.4 | none | 17.5 | 23.02 | 157.6 |
| line | drag x1 | 23.6 | 19706.2 | 23.6 | 19705.9 | -0.22 | 12.8 | none | 45.9 | 22.99 | 23.6 |
| line | drag x2 | 47.2 | 39332.9 | 47.2 | 39332.6 | -0.86 | 13.1 | none | 45.9 | 22.96 | 47.2 |
| line | drag x4 | 94.0 | 78301.2 | 94.0 | 78301.0 | -3.38 | 13.6 | none | 45.9 | 22.90 | 94.0 |
| line | drag x8 | 185.8 | 154871.6 | 185.8 | 154871.3 | -13.11 | 14.7 | none | 45.9 | 22.78 | 185.8 |
| line | drag x16 | 517.9 | 431610.2 | 517.9 | 431610.0 | -40.11 | 20.1 | tilt 468 of 600 | 37.8 | 22.54 | 517.9 |
| line | lag x0.3 | 0.0975 | 81.3 | 0.0972 | 81.0 | -0.01 | 12.4 | none | 46.5 | 4.50 | 0.0970 |
| line | lag x0.5 | 0.0667 | 55.6 | 0.0663 | 55.3 | -0.01 | 12.4 | none | 46.3 | 13.50 | 0.0661 |
| line | lag x0.7 | 0.0382 | 31.9 | 0.0378 | 31.5 | -0.00 | 12.5 | none | 46.1 | 19.20 | 0.0377 |
| line | lag x1.3 | 0.0304 | 25.3 | 0.0309 | 25.8 | +0.00 | 12.7 | none | 45.5 | 23.26 | 0.0308 |
| line | lag x1.5 | 0.0471 | 39.2 | 0.0477 | 39.8 | +0.00 | 12.7 | none | 45.3 | 22.14 | 0.0476 |
| line | lag x2 | 0.111 | 92.4 | 0.112 | 93.1 | -0.01 | 13.1 | none | 44.7 | 15.82 | 0.113 |
| line | delay 5 ms | 0.0081 | 6.8 | 0.0087 | 7.2 | +0.00 | 12.6 | none | 45.8 | 18.02 | 0.0086 |
| line | delay 10 ms | 0.0163 | 13.5 | 0.0168 | 14.0 | +0.00 | 12.6 | none | 45.7 | 13.02 | 0.0168 |
| line | delay 15 ms | 0.0240 | 20.0 | 0.0246 | 20.5 | +0.00 | 12.6 | none | 45.6 | 8.02 | 0.0245 |
| line | delay 20 ms | 0.0313 | 26.0 | 0.0319 | 26.6 | +0.00 | 12.6 | none | 45.4 | 3.02 | 0.0318 |
| line | lag x0.5 (speed form) | 0.0667 | 55.6 | 0.0663 | 55.2 | -0.01 | 12.4 | none | 46.3 | 13.50 | 0.0661 |
| line | lag x1 (speed form) | 0.0016 | 1.4 | 0.0012 | 1.0 | +0.00 | 12.6 | none | 45.8 | 23.02 | 0.0012 |
| line | lag x1.5 (speed form) | 0.0486 | 40.5 | 0.0493 | 41.1 | +0.00 | 12.7 | none | 45.3 | 22.14 | 0.0492 |
| line | lag x2 (speed form) | 0.112 | 93.1 | 0.113 | 93.8 | -0.01 | 13.1 | none | 44.7 | 15.82 | 0.113 |
| circle | mass x0.8 | 107.7 | 5669.3 | 107.7 | 5669.5 | +107.72 | 15.8 | none | 48.8 | 23.02 | 107.7 |
| circle | mass x0.9 | 53.9 | 2834.8 | 53.9 | 2835.0 | +53.86 | 15.8 | none | 48.8 | 23.02 | 53.9 |
| circle | mass x1.1 | 53.9 | 2835.4 | 53.9 | 2835.2 | -53.87 | 15.8 | none | 38.0 | 23.02 | 53.9 |
| circle | mass x1.2 | 107.7 | 5670.6 | 107.7 | 5670.5 | -107.74 | 15.9 | none | 30.0 | 23.02 | 107.7 |
| circle | mass x1.3 | 161.6 | 8505.8 | 161.6 | 8505.6 | -161.61 | 15.9 | none | 20.7 | 23.02 | 161.6 |
| circle | drag x1 | 20.7 | 1089.8 | 20.7 | 1090.0 | +0.68 | 15.3 | none | 45.8 | 22.99 | 20.7 |
| circle | drag x2 | 40.1 | 2108.8 | 40.1 | 2109.1 | +0.94 | 14.8 | none | 46.1 | 22.96 | 40.1 |
| circle | drag x4 | 75.1 | 3954.0 | 75.1 | 3954.2 | +0.52 | 14.3 | none | 46.4 | 22.90 | 75.1 |
| circle | drag x8 | 133.0 | 6999.7 | 133.0 | 6999.9 | -2.68 | 14.2 | none | 46.4 | 22.78 | 133.0 |
| circle | drag x16 | 214.6 | 11295.8 | 214.6 | 11296.0 | -12.47 | 17.5 | none | 44.7 | 22.54 | 214.6 |
| circle | lag x0.3 | 0.616 | 32.4 | 0.618 | 32.5 | +0.01 | 15.9 | none | 45.5 | 4.50 | 0.618 |
| circle | lag x0.5 | 0.439 | 23.1 | 0.441 | 23.2 | +0.00 | 15.9 | none | 45.5 | 13.50 | 0.441 |
| circle | lag x0.7 | 0.263 | 13.8 | 0.265 | 13.9 | +0.00 | 15.9 | none | 45.4 | 19.20 | 0.265 |
| circle | lag x1.3 | 0.269 | 14.2 | 0.266 | 14.0 | -0.01 | 15.8 | none | 45.3 | 23.26 | 0.266 |
| circle | lag x1.5 | 0.447 | 23.5 | 0.443 | 23.3 | -0.01 | 15.8 | none | 45.3 | 22.14 | 0.444 |
| circle | lag x2 | 0.898 | 47.3 | 0.894 | 47.1 | -0.01 | 15.7 | none | 45.1 | 15.82 | 0.895 |
| circle | delay 5 ms | 0.0744 | 3.9 | 0.0694 | 3.7 | -0.00 | 15.8 | none | 45.4 | 18.02 | 0.0694 |
| circle | delay 10 ms | 0.143 | 7.5 | 0.139 | 7.3 | -0.00 | 15.8 | none | 45.4 | 13.02 | 0.139 |
| circle | delay 15 ms | 0.212 | 11.2 | 0.208 | 11.0 | -0.00 | 15.8 | none | 45.4 | 8.02 | 0.208 |
| circle | delay 20 ms | 0.281 | 14.8 | 0.278 | 14.6 | -0.00 | 15.8 | none | 45.4 | 3.02 | 0.278 |
| circle | lag x0.5 (speed form) | 0.439 | 23.1 | 0.441 | 23.2 | +0.00 | 15.9 | none | 45.5 | 13.50 | 0.441 |
| circle | lag x1 (speed form) | 0.0191 | 1.0 | 0.0009 | 0.0 | -0.00 | 15.8 | none | 45.4 | 23.02 | 0.0009 |
| circle | lag x1.5 (speed form) | 0.448 | 23.6 | 0.444 | 23.4 | -0.01 | 15.8 | none | 45.3 | 22.14 | 0.444 |
| circle | lag x2 (speed form) | 0.899 | 47.3 | 0.896 | 47.1 | -0.01 | 15.7 | none | 45.1 | 15.82 | 0.896 |
| figure8 | mass x0.8 | 107.1 | 1648.1 | 107.1 | 1648.1 | +107.13 | 19.0 | none | 47.5 | 23.02 | 107.1 |
| figure8 | mass x0.9 | 53.6 | 824.2 | 53.6 | 824.2 | +53.57 | 19.0 | none | 47.5 | 23.02 | 53.6 |
| figure8 | mass x1.1 | 53.6 | 824.3 | 53.6 | 824.3 | -53.58 | 19.0 | none | 35.0 | 23.02 | 53.6 |
| figure8 | mass x1.2 | 107.2 | 1648.7 | 107.2 | 1648.6 | -107.16 | 18.9 | none | 27.5 | 23.02 | 107.2 |
| figure8 | mass x1.3 | 160.7 | 2473.0 | 160.7 | 2473.0 | -160.74 | 18.9 | none | 18.8 | 23.02 | 160.7 |
| figure8 | drag x1 | 11.0 | 169.3 | 11.0 | 169.6 | +1.08 | 18.2 | none | 42.9 | 22.99 | 11.0 |
| figure8 | drag x2 | 21.0 | 323.7 | 21.1 | 324.0 | +1.85 | 17.5 | none | 43.2 | 22.96 | 21.1 |
| figure8 | drag x4 | 38.7 | 594.8 | 38.7 | 595.1 | +2.79 | 16.3 | none | 43.7 | 22.90 | 38.7 |
| figure8 | drag x8 | 66.5 | 1023.3 | 66.5 | 1023.6 | +3.21 | 14.6 | none | 44.2 | 22.78 | 66.5 |
| figure8 | drag x16 | 103.7 | 1596.0 | 103.8 | 1596.3 | +1.97 | 13.3 | none | 44.6 | 22.54 | 103.8 |
| figure8 | lag x0.3 | 1.601 | 24.6 | 1.614 | 24.8 | -0.27 | 18.9 | none | 43.5 | 4.50 | 1.614 |
| figure8 | lag x0.5 | 1.129 | 17.4 | 1.143 | 17.6 | -0.19 | 18.9 | none | 43.2 | 13.50 | 1.143 |
| figure8 | lag x0.7 | 0.665 | 10.2 | 0.679 | 10.4 | -0.11 | 18.9 | none | 42.9 | 19.20 | 0.679 |
| figure8 | lag x1.3 | 0.669 | 10.3 | 0.648 | 10.0 | +0.11 | 19.0 | none | 42.2 | 23.26 | 0.649 |
| figure8 | lag x1.5 | 1.078 | 16.6 | 1.061 | 16.3 | +0.18 | 19.1 | none | 42.0 | 22.14 | 1.061 |
| figure8 | lag x2 | 2.057 | 31.7 | 2.051 | 31.6 | +0.37 | 19.1 | none | 41.9 | 15.82 | 2.052 |
| figure8 | delay 5 ms | 0.218 | 3.3 | 0.192 | 3.0 | +0.03 | 19.0 | none | 42.4 | 18.02 | 0.192 |
| figure8 | delay 10 ms | 0.409 | 6.3 | 0.387 | 6.0 | +0.07 | 18.9 | none | 42.3 | 13.02 | 0.387 |
| figure8 | delay 15 ms | 0.608 | 9.4 | 0.586 | 9.0 | +0.10 | 18.8 | none | 42.2 | 8.02 | 0.586 |
| figure8 | delay 20 ms | 0.812 | 12.5 | 0.789 | 12.1 | +0.14 | 18.7 | none | 42.2 | 3.02 | 0.790 |
| figure8 | lag x0.5 (speed form) | 1.129 | 17.4 | 1.143 | 17.6 | -0.19 | 18.9 | none | 43.2 | 13.50 | 1.143 |
| figure8 | lag x1 (speed form) | 0.0711 | 1.1 | 0.0139 | 0.2 | -0.01 | 19.0 | none | 42.4 | 23.02 | 0.0139 |
| figure8 | lag x1.5 (speed form) | 1.074 | 16.5 | 1.056 | 16.2 | +0.16 | 19.1 | none | 42.0 | 22.14 | 1.056 |
| figure8 | lag x2 (speed form) | 2.041 | 31.4 | 2.034 | 31.3 | +0.33 | 19.1 | none | 41.9 | 15.82 | 2.035 |
| figure8 | drag x1, lag x0.5 | 10.6 | 163.7 | 10.7 | 164.1 | +0.92 | 18.2 | none | 43.5 | 13.50 | 10.7 |
| figure8 | drag x1, lag x0.5, delay 10 ms | 10.8 | 165.9 | 10.8 | 166.2 | +0.97 | 18.1 | none | 43.3 | 3.50 | 10.8 |
| figure8 | drag x1, delay 10 ms | 11.2 | 171.8 | 11.2 | 172.1 | +1.14 | 18.1 | none | 42.7 | 12.99 | 11.2 |
| figure8 | drag x1, delay 20 ms | 11.3 | 174.3 | 11.4 | 174.7 | +1.20 | 18.0 | none | 42.7 | 2.99 | 11.4 |
| figure8 | drag x1, lag x1.5 | 11.4 | 175.0 | 11.4 | 175.4 | +1.23 | 18.3 | none | 42.5 | 22.06 | 11.4 |
| figure8 | drag x1, lag x1.5, delay 10 ms | 11.5 | 177.6 | 11.6 | 177.9 | +1.29 | 18.1 | none | 42.6 | 12.06 | 11.6 |
| figure8 | drag x1, lag x1.5, delay 20 ms | 11.7 | 180.1 | 11.7 | 180.4 | +1.35 | 17.8 | none | 42.7 | 2.06 | 11.7 |
| figure8 | drag x4, lag x0.5 | 38.4 | 590.9 | 38.4 | 591.2 | +2.69 | 16.3 | none | 44.2 | 13.49 | 38.4 |
| figure8 | drag x4, lag x0.5, delay 10 ms | 38.5 | 592.4 | 38.5 | 592.8 | +2.72 | 16.3 | none | 44.0 | 3.49 | 38.5 |
| figure8 | drag x4, delay 10 ms | 38.8 | 596.5 | 38.8 | 596.8 | +2.82 | 16.2 | none | 43.6 | 12.90 | 38.8 |
| figure8 | drag x4, delay 20 ms | 38.9 | 598.3 | 38.9 | 598.6 | +2.86 | 16.0 | none | 43.6 | 2.90 | 38.9 |
| figure8 | drag x4, lag x1.5 | 38.9 | 598.4 | 38.9 | 598.7 | +2.89 | 16.3 | none | 43.4 | 21.83 | 38.9 |
| figure8 | drag x4, lag x1.5, delay 10 ms | 39.0 | 600.2 | 39.0 | 600.5 | +2.93 | 16.0 | none | 43.5 | 11.83 | 39.0 |
| figure8 | drag x4, lag x1.5, delay 20 ms | 39.1 | 602.0 | 39.2 | 602.3 | +2.96 | 15.7 | none | 43.6 | 1.83 | 39.1 |
| figure8 | mass x1.2, drag x1, lag x0.5 | 106.6 | 1640.3 | 106.6 | 1640.3 | -106.18 | 18.2 | none | 28.2 | 13.50 | 106.6 |
| figure8 | mass x1.2, drag x1, lag x0.5, delay 10 ms | 106.5 | 1639.2 | 106.6 | 1639.2 | -106.11 | 18.1 | none | 28.0 | 3.50 | 106.6 |
| figure8 | mass x1.2, drag x1 | 106.4 | 1637.3 | 106.4 | 1637.3 | -105.96 | 18.2 | none | 27.9 | 23.00 | 106.4 |
| figure8 | mass x1.2, drag x1, delay 10 ms | 106.4 | 1636.3 | 106.4 | 1636.3 | -105.88 | 18.1 | none | 27.9 | 13.00 | 106.4 |
| figure8 | mass x1.2, drag x1, delay 20 ms | 106.3 | 1635.4 | 106.3 | 1635.4 | -105.81 | 18.0 | none | 27.5 | 3.00 | 106.3 |
| figure8 | mass x1.2, drag x1, lag x1.5 | 106.3 | 1634.7 | 106.3 | 1634.7 | -105.75 | 18.3 | none | 26.2 | 22.08 | 106.3 |
| figure8 | mass x1.2, drag x1, lag x1.5, delay 10 ms | 106.2 | 1633.9 | 106.2 | 1633.9 | -105.68 | 18.1 | none | 25.4 | 12.08 | 106.2 |
| figure8 | mass x1.2, drag x1, lag x1.5, delay 20 ms | 106.2 | 1633.2 | 106.2 | 1633.2 | -105.62 | 17.9 | none | 24.2 | 2.08 | 106.2 |
| figure8 | mass x1.2, drag x4, lag x0.5 | 109.9 | 1690.9 | 109.9 | 1691.0 | -104.06 | 16.5 | none | 29.0 | 13.49 | 109.9 |
| figure8 | mass x1.2, drag x4, lag x0.5, delay 10 ms | 109.9 | 1690.7 | 109.9 | 1690.7 | -104.01 | 16.4 | none | 28.9 | 3.49 | 109.9 |
| figure8 | mass x1.2, drag x4 | 109.9 | 1690.1 | 109.9 | 1690.2 | -103.92 | 16.5 | none | 28.7 | 22.92 | 109.9 |
| figure8 | mass x1.2, drag x4, delay 10 ms | 109.8 | 1689.9 | 109.9 | 1690.0 | -103.87 | 16.3 | none | 28.7 | 12.92 | 109.9 |
| figure8 | mass x1.2, drag x4, delay 20 ms | 109.8 | 1689.7 | 109.8 | 1689.8 | -103.82 | 16.2 | none | 28.7 | 2.92 | 109.8 |
| figure8 | mass x1.2, drag x4, lag x1.5 | 109.8 | 1689.4 | 109.8 | 1689.5 | -103.78 | 16.4 | none | 28.1 | 21.88 | 109.8 |
| figure8 | mass x1.2, drag x4, lag x1.5, delay 10 ms | 109.8 | 1689.3 | 109.8 | 1689.4 | -103.73 | 16.2 | none | 27.4 | 11.88 | 109.8 |
| figure8 | mass x1.2, drag x4, lag x1.5, delay 20 ms | 109.8 | 1689.2 | 109.8 | 1689.3 | -103.68 | 16.0 | none | 26.2 | 1.88 | 109.8 |

## Unstable points

| Flight | Fault | First active limit (s) | Loss of control (s) | Largest error (mm) | Largest tilt (°) | Active limits (periods) | 0.5 ms: loss (s) | 0.5 ms: largest error (mm) |
|---|---|---|---|---|---|---|---|---|
| hover | lag x0.15 | 1.28 | not lost in 30 s | 229 | 10.1 | box+ 2837, box- 2356, rate 2861, tilt 206, of 3000 | not lost in 30 s | 246 |
| hover | lag x3 | 20.26 | 21.37 | 150 | 59.8 | box+ 67, box- 14, rate 77, tilt 57, of 2137 | 20.32 | 240 |
| hover | lag x4 | 4.50 | 5.08 | 106 | 59.2 | box+ 32, box- 8, rate 38, tilt 36, of 508 | 5.06 | 119 |
| hover | delay 30 ms | 2.80 | 3.36 | 94 | 58.3 | box+ 49, box- 36, rate 42, tilt 25, of 336 | 3.23 | 72 |
| hover | delay 40 ms | 1.43 | 1.82 | 83 | 49.0 | box+ 31, box- 22, rate 33, tilt 23, of 182 | 1.83 | 103 |
| hover | delay 60 ms | 1.03 | 1.28 | 63 | 48.6 | box+ 25, box- 18, rate 23, tilt 21, of 128 | 1.29 | 71 |
| hover | delay 80 ms | 0.91 | 1.09 | 42 | 52.5 | box+ 11, box- 9, rate 14, tilt 12, of 109 | 1.09 | 42 |
| line | lag x0.15 | 0.88 | not lost in 30 s | 253 | 12.5 | box+ 2884, box- 2560, rate 2904, tilt 164, of 3000 | not lost in 30 s | 257 |
| line | lag x3 | 8.87 | 10.21 | 153 | 59.1 | box+ 64, box- 14, rate 77, tilt 56, of 1021 | 9.69 | 153 |
| line | lag x4 | 1.59 | 2.39 | 155 | 59.7 | box+ 50, box- 12, rate 60, tilt 56, of 239 | 2.38 | 158 |
| line | delay 30 ms | 1.72 | 2.27 | 70 | 59.0 | box+ 45, box- 32, rate 42, tilt 22, of 227 | 2.29 | 137 |
| line | delay 40 ms | 0.91 | 1.16 | 38 | 52.2 | box+ 25, box- 20, rate 23, tilt 17, of 116 | 1.17 | 46 |
| line | delay 60 ms | 0.58 | 0.71 | 20 | 58.8 | box+ 13, box- 9, rate 12, tilt 11, of 71 | 0.71 | 21 |
| line | delay 80 ms | 0.35 | 0.60 | 27 | 56.3 | box+ 14, box- 11, rate 22, tilt 18, of 60 | 0.60 | 27 |
| circle | lag x0.15 | 1.22 | not lost in 30 s | 900 | 32.5 | box+ 2864, box- 2161, rate 2871, tilt 2117, of 3000 | not lost in 30 s | 969 |
| circle | lag x3 | 14.14 | 17.85 | 332 | 56.7 | box+ 130, box- 42, rate 195, tilt 201, of 1785 | 17.07 | 278 |
| circle | lag x4 | 3.37 | 4.38 | 160 | 59.6 | box+ 55, box- 11, rate 76, tilt 81, of 438 | 4.36 | 172 |
| circle | delay 30 ms | 2.84 | 3.38 | 108 | 59.0 | box+ 46, box- 33, rate 44, tilt 35, of 338 | 3.27 | 119 |
| circle | delay 40 ms | 1.48 | 1.74 | 25 | 57.6 | box+ 24, box- 21, rate 23, tilt 19, of 174 | 1.74 | 31 |
| circle | delay 60 ms | 0.95 | 1.18 | 44 | 46.8 | box+ 23, box- 11, rate 22, tilt 18, of 118 | 1.19 | 50 |
| circle | delay 80 ms | 0.78 | 0.98 | 45 | 52.3 | box+ 10, box- 8, rate 16, tilt 12, of 98 | 0.98 | 45 |
| figure8 | lag x0.15 | 0.84 | not lost in 30 s | 514 | 26.6 | box+ 2906, box- 2148, rate 2913, tilt 1212, of 3000 | not lost in 30 s | 557 |
| figure8 | lag x3 | 6.37 | 10.00 | 237 | 58.2 | box+ 108, box- 39, rate 154, tilt 153, of 1000 | 9.28 | 216 |
| figure8 | lag x4 | 0.95 | 2.28 | 348 | 57.7 | box+ 67, box- 23, rate 92, tilt 93, of 228 | 2.28 | 363 |
| figure8 | delay 30 ms | 1.60 | 1.99 | 48 | 58.6 | box+ 34, box- 24, rate 35, tilt 25, of 199 | 1.99 | 80 |
| figure8 | delay 40 ms | 0.78 | 1.17 | 72 | 51.7 | box+ 33, box- 22, rate 31, tilt 24, of 117 | 1.18 | 87 |
| figure8 | delay 60 ms | 0.57 | 0.85 | 110 | 51.6 | box+ 28, box- 27, rate 26, tilt 23, of 85 | 0.85 | 113 |
| figure8 | delay 80 ms | 0.47 | 0.60 | 25 | 57.4 | box+ 13, box- 12, rate 11, tilt 10, of 60 | 0.60 | 26 |
| figure8 | drag x1, lag x0.5, delay 20 ms | 1.58 | 3.48 | 996 | 51.1 | box+ 183, box- 164, rate 181, tilt 146, alt 16, of 348 | 3.55 | 996 |
| figure8 | drag x4, lag x0.5, delay 20 ms | 1.51 | not lost in 30 s | 763 | 44.9 | box+ 2812, box- 2138, rate 2793, tilt 2054, of 3000 | 7.74 | 999 |
| figure8 | mass x1.2, drag x1, lag x0.5, delay 20 ms | 1.43 | 2.78 | 984 | 43.5 | box+ 125, box- 97, rate 113, tilt 90, alt 16, of 278 | 2.69 | 998 |
| figure8 | mass x1.2, drag x4, lag x0.5, delay 20 ms | 1.43 | 12.52 | 993 | 47.9 | box+ 849, box- 344, rate 593, tilt 251, alt 16, of 1252 | 5.92 | 998 |
