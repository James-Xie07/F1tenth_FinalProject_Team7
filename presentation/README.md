# Presentation (10 min): AnCARa Messi — obstacle-aware ball dribbling

**Deck:** https://claude.ai/artifact/R2rLesXtp8MZBR63cSrEk5 (Slides artifact, 27 slides, speaker notes on every slide; edit it
in the browser, or download as PowerPoint / PDF from its share menu). Owner-private until shared.

* `deck_source/project/` — the deck's files as published (deck.json, deck.css, one HTML file per slide), for reference.
* `media/tracks.png` — the 23 world circuits with lap time / mean speed (E34). `python3 presentation/scripts/make_tracks_montage.py`
  from the repo root (needs ball_dribble/paths/rt_*.csv).
* `media/detector_old_vs_new.gif` — old 'core' detector vs the robust one on the owner's camera bags (E37).
  `scripts/make_detector_gif.py` reads frames extracted from cam_bags/cam_dbg and cam_dbg_3 (colour png + depth png +
  index.json per bag, every 2nd frame); the extraction step is not in the repo (`ros2 bag` → png, see EXPERIMENT_LOG E37).
* Football view: cover = `videos/50_*` (full Levine lap, static + moving); "reel" slide after the demo = `46_*` and `47_*`; made with
  `ball_dribble/scripts/make_football_video.py` (see videos/README).
* Slide "notch" (after "On the real car", added 2026-12-10): the V-notch pusher in the car-stack sim, clips `videos/51_*`
  and `52_*`, numbers from EXPERIMENT_LOG E40 §9, E41, E42; two rows from E45 added 2026-12-11 (final code re-benchmarked: no regression;
  the sim-only `mpc_ref_trailer` result).
* Slide "mounts" (after "System", added 2026-12-11): gripper versions (U → V → light V) and the 19° camera mount; images
  are crops of the owner's HEIC photos (converted with pillow-heif; the originals were removed 2026-12-14) in `media/mounts/`, which also holds `v_claws_photo.jpg` and `v_notch_wedge_photo.jpg`; the 19° numbers are from EXPERIMENT_LOG E22.
* Slides "kicking" / "kickdemos" updated 2026-12-11 with EXPERIMENT_LOG E46: a table row for the hybrid (23/23 laps, 33 kicks,
  all re-caught), the result line, a "What works: straight kicks" card, and on "kickdemos" clip `videos/64_*` (Monza, the kick
  that pays) in place of the solenoid best case (42).
* Other clips are from `videos/` (40, 41, 31, 36, 38, 42 (until 2026-12-11), 39, 45, 64, 23, 35, 24, 14) and real camera frames from
  `ball_dribble/test/data/cam_frames`.

Placeholders to fill in: team member names (cover), the real-car video and its run details (slide "On the real car").
