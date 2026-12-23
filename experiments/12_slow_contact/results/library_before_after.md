# Library replay, before (main 25a00d3) and after (feat/44-slow-contact)

Machine: Darwin arm64 arm. Live: causal settings, 50 Hz, max_queries 600, no tag, seeded on the move's first pose (unseeded where that pose is out of reach). Protect: FilterV2.run; before, with the move's name as tag (the list applied to waiting, mini-deep-sleep, toc-toc-toc). Predicted contacts: frames whose predicted head rule < 0 (head) or rod value below min(8, 0.1 (v - 20)) mm (rods), on the output.

Qualify as slow contact in protect: mini-deep-sleep, toc-toc-toc, waiting, wake-mini-up.
Allowed on some live tick: mini-deep-sleep, toc-toc-toc, waiting, wake-mini-up, grid_snap.

## protect: 1 of 107 moves changed (min gap, max shift, predicted head/rod beyond 0.01 mm, or contact counts)

| move | allowed frames | toggles | in band not allowed | min out gap b/a | max shift b/a | head contacts b/a (min rule) | rod contacts b/a (min) |
|---|---|---|---|---|---|---|---|
| wake-mini-up | 784/784 | 0 | 0 | 3.00 / -6.12 | 14.9 / 17.4 | 0 / 166 (0.47 / -11.70) | 0 / 0 (5.34 / 5.34) |

## live: 5 of 107 moves changed (min gap, max shift, predicted head/rod beyond 0.01 mm, or contact counts)

| move | allowed frames | toggles | in band not allowed | min out gap b/a | max shift b/a | head contacts b/a (min rule) | rod contacts b/a (min) |
|---|---|---|---|---|---|---|---|
| mini-deep-sleep | 800/800 | 0 | 0 | -4.72 / -5.96 | 15.4 / 1.0 | 35 / 800 (-7.66 / -9.21) | 0 / 0 (9.29 / 9.96) |
| toc-toc-toc | 669/669 | 0 | 0 | -4.65 / -5.94 | 8.6 / 1.2 | 669 / 669 (-7.37 / -8.61) | 0 / 0 (9.56 / 9.93) |
| waiting | 498/498 | 0 | 0 | -4.39 / -6.20 | 6.2 / 1.1 | 498 / 498 (-7.71 / -8.25) | 0 / 0 (9.72 / 9.76) |
| wake-mini-up | 122/784 | 1 | 3 | -4.41 / -6.11 | 15.6 / 17.7 | 20 / 133 (-8.29 / -11.71) | 0 / 0 (5.34 / 5.34) |
| grid_snap | 22/422 | 1 | 148 | 0.13 / 0.13 | 4.1 / 3.7 | 12 / 49 (-4.26 / -4.26) | 0 / 0 (4.20 / 4.11) |

## The three resting moves, live, against main with their names as tags

| move | variant | min out gap | max shift | head contacts | allowed frames |
|---|---|---|---|---|---|
| waiting | main, tag, seeded | -6.20 | 1.09 | 498 | 498/498 |
| waiting | main, tag, unseeded | -6.20 | 1.09 | 498 | 498/498 |
| waiting | main, no tag, seeded | -4.39 | 6.25 | 498 | 0/498 |
| waiting | after, seeded | -6.20 | 1.09 | 498 | 498/498 |
| waiting | after, unseeded | -6.20 | 12.37 | 488 | 495/498 |
| mini-deep-sleep | main, tag, seeded | -5.96 | 1.03 | 800 | 800/800 |
| mini-deep-sleep | main, tag, unseeded | -5.96 | 1.03 | 800 | 800/800 |
| mini-deep-sleep | main, no tag, seeded | -4.72 | 15.39 | 35 | 0/800 |
| mini-deep-sleep | after, seeded | -5.96 | 1.03 | 800 | 800/800 |
| mini-deep-sleep | after, unseeded | -5.70 | 12.32 | 790 | 797/800 |
| toc-toc-toc | main, tag, seeded | -5.94 | 1.22 | 669 | 669/669 |
| toc-toc-toc | main, tag, unseeded | -5.94 | 1.22 | 669 | 669/669 |
| toc-toc-toc | main, no tag, seeded | -4.65 | 8.59 | 669 | 0/669 |
| toc-toc-toc | after, seeded | -5.94 | 1.22 | 669 | 669/669 |
| toc-toc-toc | after, unseeded | -5.88 | 11.93 | 659 | 666/669 |

## Max closing speed [mm/s] over 60 ms while allowed, within 6 mm: output gap / predicted measured gap

| move | protect | live seeded | live unseeded | main with tag: protect / live |
|---|---|---|---|---|
| waiting | 3.7 / 4.4 | 3.6 / 4.2 | 19.7 / 10.9 | 3.7 / 4.4; 3.6 / 4.2 |
| mini-deep-sleep | 3.4 / 8.2 | 3.2 / 7.8 | 20.9 / 11.2 | 3.4 / 8.2; 3.2 / 7.8 |
| toc-toc-toc | 3.0 / 7.3 | 3.0 / 7.2 | 19.9 / 9.5 | 3.0 / 7.3; 3.0 / 7.2 |
| wake-mini-up | 8.2 / 18.7 | 3.8 / 10.3 | 17.0 / 9.5 | not listed |
| grid_snap | - / - | 0.0 / 0.2 | 17.1 / 12.8 | not listed |

## Live, no reset: a move, then waiting (seeded on the first move's first pose)

| before waiting | after: waiting frames allowed, min / last output gap | main, waiting tagged |
|---|---|---|
| neutral | 0/498, 3.29 / 3.57 | 498/498, -6.20 / -5.75 |
| dying1 | 0/498, 3.14 / 3.62 | 498/498, -5.92 / -5.75 |
| lonely1 | 0/498, 3.14 / 3.57 | 498/498, -6.20 / -5.75 |
| curious1 | 0/498, 3.21 / 3.57 | 498/498, -6.20 / -5.75 |
| mini-deep-sleep | 498/498, -6.20 / -5.75 | 498/498, -6.20 / -5.75 |

## Cost per tick on this Mac (Apple arm64, Rust cost_s), not the CM4

Interleaved runs (main, branch, main, branch) on 14 moves, all ticks pooled; run 2 shown, run 1 within 5 %. Live: seeded, untagged, 50 Hz, max_queries 600. Protect: per-tick gate cost (shaping apart); main with tags.

| mode | build | p50 / p99 / max us | GJK queries p50 / p99 / max |
|---|---|---|---|
| live | main | 245 / 1433 / 1872 | 24 / 308 / 376 |
| live | branch | 155 / 643 / 1318 | 8 / 80 / 155 |
| protect | main | 639 / 7259 / 36102 | 37 / 698 / 2056 |
| protect | branch | 623 / 7236 / 36369 | 33 / 651 / 2055 |

| move | live main p50/p99/max us, max q | live branch | protect main | protect branch |
|---|---|---|---|---|
| waiting | 700 / 1670 / 1872, 272 q | 17 / 68 / 73, 8 q | 67 / 313 / 336, 44 q | 38 / 273 / 287, 36 q |
| mini-deep-sleep | 337 / 899 / 1018, 243 q | 15 / 68 / 76, 11 q | 59 / 296 / 338, 44 q | 35 / 266 / 298, 36 q |
| toc-toc-toc | 895 / 1543 / 1689, 376 q | 10 / 65 / 78, 10 q | 57 / 289 / 318, 45 q | 34 / 262 / 288, 36 q |
| wake-mini-up | 165 / 545 / 922, 212 q | 155 / 273 / 932, 99 q | 652 / 7148 / 11968, 1195 q | 28 / 271 / 337, 47 q |
| lonely1 | 196 / 460 / 686, 65 q | 196 / 459 / 704, 64 q | 638 / 6059 / 6110, 242 q | 633 / 6030 / 6137, 240 q |
| dying1 | 298 / 921 / 972, 156 q | 289 / 896 / 1028, 155 q | 683 / 15607 / 19992, 1164 q | 666 / 15603 / 20444, 1162 q |
| side_peekaboo | 226 / 415 / 487, 103 q | 222 / 423 / 510, 102 q | 701 / 7310 / 21098, 2056 q | 694 / 7287 / 21098, 2055 q |
| headbanger_combo | 325 / 1011 / 1372, 57 q | 316 / 996 / 1318, 56 q | 734 / 17190 / 36102, 1500 q | 727 / 17352 / 36369, 1499 q |
| fear1 | 157 / 537 / 802, 95 q | 151 / 474 / 824, 95 q | 655 / 6634 / 6940, 473 q | 641 / 6498 / 6550, 470 q |
| grid_snap | 234 / 651 / 966, 90 q | 234 / 656 / 816, 78 q | 652 / 7333 / 11460, 443 q | 642 / 7220 / 11087, 442 q |
| curious1 | 142 / 292 / 349, 34 q | 141 / 293 / 354, 34 q | 635 / 878 / 6192, 242 q | 632 / 779 / 6420, 240 q |
| cheerful1 | 148 / 456 / 476, 0 q | 142 / 431 / 459, 0 q | 636 / 749 / 763, 72 q | 634 / 741 / 834, 70 q |
| helpful1 | 142 / 563 / 776, 90 q | 138 / 558 / 747, 90 q | 659 / 6038 / 6108, 281 q | 646 / 5998 / 6117, 280 q |
| dance2 | 185 / 611 / 1057, 116 q | 182 / 595 / 1062, 115 q | 649 / 6625 / 17055, 784 q | 645 / 6588 / 16975, 782 q |

## Every move (after): protect | live

| move | P allowed | P min gap | P shift | P head/rod contacts | L allowed | L toggles | L min gap | L shift | L head/rod contacts | L vclose allowed |
|---|---|---|---|---|---|---|---|---|---|---|
| amazed1 | 0 | 10.61 | 0.0 | 0/0 | 0 | 0 | 10.61 | 0.0 | 0/0 | - |
| anxiety1 | 0 | 3.29 | 3.7 | 0/0 | 0 | 0 | 3.16 | 4.5 | 0/0 | - |
| attentive1 | 0 | 16.62 | 0.0 | 0/0 | 0 | 0 | 13.00 | 0.0 | 0/0 | - |
| attentive2 | 0 | 18.69 | 0.0 | 0/0 | 0 | 0 | 13.00 | 0.0 | 0/0 | - |
| boredom1 | 0 | 13.82 | 0.0 | 0/0 | 0 | 0 | 13.00 | 0.0 | 0/0 | - |
| boredom2 | 0 | 9.71 | 34.5 | 0/0 | 0 | 0 | 9.71 | 9.1 | 0/0 | - |
| calming1 | 0 | 16.40 | 13.4 | 0/0 | 0 | 0 | 13.00 | 12.2 | 0/0 | - |
| cheerful1 | 0 | 34.28 | 10.8 | 0/0 | 0 | 0 | 13.00 | 10.8 | 0/0 | - |
| come1 | 0 | 20.72 | 6.0 | 0/0 | 0 | 0 | 13.00 | 6.0 | 0/0 | - |
| confused1 | 0 | 27.61 | 11.3 | 0/0 | 0 | 0 | 13.00 | 11.3 | 0/0 | - |
| contempt1 | 0 | 23.83 | 15.8 | 0/0 | 0 | 0 | 13.00 | 15.8 | 0/0 | - |
| curious1 | 0 | 10.15 | 11.6 | 0/0 | 0 | 0 | 10.15 | 9.6 | 0/0 | - |
| dance1 | 0 | 17.40 | 0.0 | 0/0 | 0 | 0 | 13.00 | 0.0 | 0/0 | - |
| dance2 | 0 | 3.66 | 39.2 | 0/0 | 0 | 0 | 3.18 | 41.0 | 0/0 | - |
| dance3 | 0 | 4.56 | 29.4 | 0/0 | 0 | 0 | 4.16 | 12.8 | 0/0 | - |
| disgusted1 | 0 | 6.90 | 2.5 | 0/0 | 0 | 0 | 6.99 | 2.5 | 0/0 | - |
| displeased1 | 0 | 6.55 | 1.3 | 0/0 | 0 | 0 | 6.91 | 2.1 | 0/0 | - |
| displeased2 | 0 | 18.82 | 0.0 | 0/0 | 0 | 0 | 13.00 | 0.0 | 0/0 | - |
| downcast1 | 0 | 6.06 | 0.0 | 0/0 | 0 | 0 | 6.06 | 0.0 | 0/0 | - |
| dying1 | 0 | 3.60 | 47.1 | 0/0 | 0 | 0 | 3.54 | 41.8 | 0/0 | - |
| electric1 | 0 | 15.36 | 0.0 | 0/0 | 0 | 0 | 13.00 | 2.9 | 0/0 | - |
| enthusiastic1 | 0 | 16.93 | 3.8 | 0/0 | 0 | 0 | 13.00 | 4.2 | 0/0 | - |
| enthusiastic2 | 0 | 5.60 | 7.1 | 0/0 | 0 | 0 | 4.31 | 6.2 | 0/0 | - |
| exhausted1 | 0 | 5.13 | 0.3 | 0/0 | 0 | 0 | 5.08 | 0.2 | 0/0 | - |
| fear1 | 0 | 11.63 | 12.6 | 0/0 | 0 | 0 | 11.30 | 12.6 | 0/0 | - |
| frustrated1 | 0 | 3.74 | 5.9 | 0/0 | 0 | 0 | 4.08 | 6.7 | 0/0 | - |
| furious1 | 0 | 5.64 | 1.9 | 0/0 | 0 | 0 | 5.48 | 2.5 | 0/0 | - |
| go_away1 | 0 | 15.74 | 28.0 | 0/0 | 0 | 0 | 13.00 | 14.0 | 0/0 | - |
| grateful1 | 0 | 6.01 | 2.6 | 0/0 | 0 | 0 | 6.09 | 5.6 | 0/0 | - |
| helpful1 | 0 | 7.39 | 4.4 | 0/0 | 0 | 0 | 4.92 | 3.0 | 0/0 | - |
| helpful2 | 0 | 16.67 | 0.0 | 0/0 | 0 | 0 | 13.00 | 0.0 | 0/0 | - |
| impatient1 | 0 | 19.17 | 0.0 | 0/0 | 0 | 0 | 13.00 | 0.0 | 0/0 | - |
| impatient2 | 0 | 11.18 | 0.0 | 0/0 | 0 | 0 | 11.18 | 0.0 | 0/0 | - |
| incomprehensible2 | 0 | 15.06 | 2.7 | 0/0 | 0 | 0 | 13.00 | 1.9 | 0/0 | - |
| indifferent1 | 0 | 3.69 | 0.0 | 0/0 | 0 | 0 | 4.28 | 1.8 | 0/0 | - |
| inquiring1 | 0 | 17.46 | 0.0 | 0/0 | 0 | 0 | 13.00 | 0.0 | 0/0 | - |
| inquiring2 | 0 | 17.11 | 0.0 | 0/0 | 0 | 0 | 13.00 | 0.0 | 0/0 | - |
| inquiring3 | 0 | 21.29 | 0.0 | 0/0 | 0 | 0 | 13.00 | 0.0 | 0/0 | - |
| irritated1 | 0 | 5.48 | 0.5 | 0/0 | 0 | 0 | 5.66 | 1.6 | 0/0 | - |
| irritated2 | 0 | 4.10 | 22.4 | 0/0 | 0 | 0 | 4.13 | 23.9 | 0/0 | - |
| laughing1 | 0 | 12.60 | 0.0 | 0/0 | 0 | 0 | 12.60 | 1.4 | 0/0 | - |
| laughing2 | 0 | 14.06 | 0.0 | 0/0 | 0 | 0 | 13.00 | 1.4 | 0/0 | - |
| lonely1 | 0 | 4.25 | 10.5 | 0/0 | 0 | 0 | 4.03 | 10.4 | 0/0 | - |
| lost1 | 0 | 8.39 | 9.2 | 0/0 | 0 | 0 | 8.36 | 8.1 | 0/0 | - |
| loving1 | 0 | 3.30 | 0.2 | 0/0 | 0 | 0 | 3.91 | 0.9 | 0/0 | - |
| mini-deep-sleep | 800 | -5.96 | 1.0 | 800/0 | 800 | 0 | -5.96 | 1.0 | 800/0 | 3.2 |
| no1 | 0 | 13.63 | 0.0 | 0/0 | 0 | 0 | 13.00 | 0.0 | 0/0 | - |
| no_excited1 | 0 | 5.54 | 3.3 | 0/0 | 0 | 0 | 6.02 | 4.1 | 0/0 | - |
| no_sad1 | 0 | 3.18 | 3.6 | 0/0 | 0 | 0 | 3.28 | 3.2 | 0/0 | - |
| oops1 | 0 | 5.06 | 6.7 | 0/0 | 0 | 0 | 7.98 | 9.5 | 0/0 | - |
| oops2 | 0 | 13.87 | 3.8 | 0/0 | 0 | 0 | 13.00 | 4.9 | 0/0 | - |
| proud1 | 0 | 19.91 | 0.0 | 0/0 | 0 | 0 | 13.00 | 0.0 | 0/0 | - |
| proud2 | 0 | 13.71 | 0.0 | 0/0 | 0 | 0 | 13.00 | 0.0 | 0/0 | - |
| proud3 | 0 | 9.99 | 7.3 | 0/0 | 0 | 0 | 9.99 | 7.7 | 0/0 | - |
| rage1 | 0 | 16.41 | 9.9 | 0/0 | 0 | 0 | 13.00 | 9.4 | 0/0 | - |
| relief1 | 0 | 4.98 | 0.0 | 0/0 | 0 | 0 | 4.98 | 0.6 | 0/0 | - |
| relief2 | 0 | 4.57 | 4.9 | 0/0 | 0 | 0 | 4.64 | 4.9 | 0/0 | - |
| reprimand1 | 0 | 4.59 | 30.7 | 0/0 | 0 | 0 | 4.90 | 30.7 | 0/0 | - |
| reprimand2 | 0 | 6.73 | 45.7 | 0/0 | 0 | 0 | 10.73 | 15.5 | 0/0 | - |
| reprimand3 | 0 | 13.64 | 20.5 | 0/0 | 0 | 0 | 13.00 | 20.5 | 0/0 | - |
| resigned1 | 0 | 10.70 | 0.0 | 0/0 | 0 | 0 | 10.70 | 1.1 | 0/0 | - |
| sad1 | 0 | 3.15 | 5.4 | 0/0 | 0 | 0 | 3.00 | 5.3 | 0/0 | - |
| sad2 | 0 | 4.75 | 3.1 | 0/0 | 0 | 0 | 5.00 | 3.1 | 0/0 | - |
| scared1 | 0 | 3.30 | 9.3 | 0/0 | 0 | 0 | 3.39 | 10.9 | 0/0 | - |
| serenity1 | 0 | 18.58 | 0.0 | 0/0 | 0 | 0 | 13.00 | 0.0 | 0/0 | - |
| shy1 | 0 | 3.30 | 2.7 | 0/0 | 0 | 0 | 3.53 | 4.5 | 0/0 | - |
| sleep1 | 0 | 11.07 | 12.4 | 0/0 | 0 | 0 | 11.07 | 12.8 | 0/0 | - |
| success1 | 0 | 8.34 | 10.6 | 0/0 | 0 | 0 | 11.99 | 10.6 | 0/0 | - |
| success2 | 0 | 20.19 | 0.4 | 0/0 | 0 | 0 | 13.00 | 3.7 | 0/0 | - |
| surprised1 | 0 | 10.07 | 1.9 | 0/0 | 0 | 0 | 10.07 | 1.9 | 0/0 | - |
| surprised2 | 0 | 13.71 | 7.3 | 0/0 | 0 | 0 | 13.00 | 6.7 | 0/0 | - |
| switch-personality | 0 | 3.03 | 18.2 | 0/0 | 0 | 0 | 3.01 | 24.8 | 0/0 | - |
| thoughtful1 | 0 | 16.71 | 0.0 | 0/0 | 0 | 0 | 13.00 | 0.0 | 0/0 | - |
| thoughtful2 | 0 | 8.33 | 0.0 | 0/0 | 0 | 0 | 8.33 | 0.0 | 0/0 | - |
| tired1 | 0 | 14.22 | 2.7 | 0/0 | 0 | 0 | 13.00 | 2.7 | 0/0 | - |
| toc-toc-toc | 669 | -5.94 | 1.2 | 669/0 | 669 | 0 | -5.94 | 1.2 | 669/0 | 3.0 |
| uncertain1 | 0 | 18.04 | 0.0 | 0/0 | 0 | 0 | 13.00 | 0.0 | 0/0 | - |
| uncomfortable1 | 0 | 12.67 | 0.0 | 0/0 | 0 | 0 | 12.67 | 0.0 | 0/0 | - |
| understanding1 | 0 | 31.90 | 12.8 | 0/0 | 0 | 0 | nan | 9.8 | 0/0 | - |
| understanding2 | 0 | 22.98 | 9.6 | 0/0 | 0 | 0 | 13.00 | 9.6 | 0/0 | - |
| waiting | 498 | -6.20 | 1.1 | 498/0 | 498 | 0 | -6.20 | 1.1 | 498/0 | 3.6 |
| wake-mini-up | 784 | -6.12 | 17.4 | 166/0 | 122 | 1 | -6.11 | 17.7 | 133/0 | 3.8 |
| welcoming1 | 0 | 16.03 | 0.0 | 0/0 | 0 | 0 | 13.00 | 0.0 | 0/0 | - |
| welcoming2 | 0 | 5.27 | 5.0 | 0/0 | 0 | 0 | 5.22 | 5.0 | 0/0 | - |
| write-tag | 0 | 3.07 | 15.6 | 0/0 | 0 | 0 | 3.02 | 17.1 | 0/0 | - |
| yes1 | 0 | 25.90 | 11.9 | 0/0 | 0 | 0 | 13.00 | 11.9 | 0/0 | - |
| yes_sad1 | 0 | 27.06 | 12.9 | 0/0 | 0 | 0 | 13.00 | 12.9 | 0/0 | - |
| simple_nod | 0 | 8.58 | 0.0 | 0/0 | 0 | 0 | 8.58 | 1.3 | 0/0 | - |
| head_tilt_roll | 0 | 13.89 | 0.0 | 0/0 | 0 | 0 | 13.00 | 0.0 | 0/0 | - |
| side_to_side_sway | 0 | 15.11 | 24.0 | 0/0 | 0 | 0 | 13.00 | 14.8 | 0/0 | - |
| dizzy_spin | 0 | 11.40 | 0.0 | 0/0 | 0 | 0 | 11.40 | 0.0 | 0/0 | - |
| stumble_and_recover | 0 | 6.88 | 0.0 | 0/0 | 0 | 0 | 6.88 | 0.0 | 0/0 | - |
| headbanger_combo | 0 | 8.66 | 14.1 | 0/0 | 0 | 0 | 6.90 | 36.0 | 0/0 | - |
| interwoven_spirals | 0 | 3.30 | 4.0 | 0/0 | 0 | 0 | 3.30 | 4.7 | 0/0 | - |
| sharp_side_tilt | 0 | 9.82 | 0.0 | 0/0 | 0 | 0 | 10.35 | 1.0 | 0/0 | - |
| side_peekaboo | 0 | 3.03 | 10.7 | 0/0 | 0 | 0 | 3.03 | 14.0 | 0/0 | - |
| yeah_nod | 0 | 11.46 | 0.0 | 0/0 | 0 | 0 | 11.46 | 0.5 | 0/0 | - |
| uh_huh_tilt | 0 | 8.12 | 0.0 | 0/0 | 0 | 0 | 8.12 | 0.0 | 0/0 | - |
| neck_recoil | 0 | 19.84 | 0.0 | 0/0 | 0 | 0 | 13.00 | 10.1 | 0/0 | - |
| chin_lead | 0 | 4.12 | 24.1 | 0/0 | 0 | 0 | 4.77 | 9.2 | 0/0 | - |
| groovy_sway_and_roll | 0 | 13.88 | 6.7 | 0/0 | 0 | 0 | 13.00 | 9.5 | 0/0 | - |
| chicken_peck | 0 | 3.30 | 1.9 | 0/0 | 0 | 0 | 3.66 | 2.6 | 0/0 | - |
| side_glance_flick | 0 | 3.30 | 3.5 | 0/0 | 0 | 0 | 3.25 | 2.3 | 0/0 | - |
| polyrhythm_combo | 0 | 14.24 | 0.0 | 0/0 | 0 | 0 | 13.00 | 0.0 | 0/0 | - |
| grid_snap | 0 | 4.61 | 6.5 | 0/0 | 22 | 1 | 0.13 | 3.7 | 49/0 | 0.0 |
| pendulum_swing | 0 | 7.99 | 0.0 | 0/0 | 0 | 0 | 7.99 | 0.0 | 0/0 | - |
| jackson_square | 0 | 3.00 | 19.2 | 0/0 | 0 | 0 | 3.01 | 16.3 | 0/0 | - |
