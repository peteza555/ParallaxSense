# AI training data

Each CSV contains pose measurements from one webcam collection session. The files contain landmark-derived numeric features, timestamps, a session identifier, and the `good` or `bad` label; they do not contain camera images or video.

## Collect a session

From the repository root, create separate good and bad sessions with the commands in the main [README](../../README.md):

```bash
ai/.venv/Scripts/python ai/posture_ai.py collect good
ai/.venv/Scripts/python ai/posture_ai.py collect bad
```

The default duration is 60 seconds. Keep the camera position and framing consistent between the two labels. For `good`, sit upright in the intended working position. For `bad`, record the posture conditions the project should recognize, such as leaning forward, slouching, leaning sideways, or sitting too close to the screen. Collect more than one session for each label and vary sessions naturally; adjacent video frames are highly correlated.

Use a folder for each contributor and leave the generated session filename intact:

```text
ai/data/<contributor>/<timestamp>-good.csv
ai/data/<contributor>/<timestamp>-bad.csv
```

The collector uses `git user.name` as the folder name by default; pass `--who <name>` to choose a stable folder name explicitly. Commit only your own CSV files. Do not put images, video, credentials, or sessions that were not collected with the stated label in this directory. Move cancelled or mislabeled sessions to `ai/_excluded/` so model training will skip them.

## CSV and training notes

The header starts with `t,session,label`, followed by the 20 feature columns defined in `ai/posture_ai.py`. Keep the header and row format unchanged. The model trains from CSV files under `ai/data/`; files in `ai/_excluded/` are not included. Its reported session holdout uses the final 20% of each session, rather than randomly splitting adjacent frames. When data from multiple contributors is available, training also reports performance on a contributor it held out.

After collecting data, run `ai/posture_ai.py train` using the virtual environment described in the main README. The model, downloaded MediaPipe task, and metrics are generated under `ai/model/` and are intentionally not committed. Share the source CSV sessions so teammates can train their own local model.
