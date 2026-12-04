# CAIMEx Prompt Design and Reliability Notes: Aerionix Agro-Bot

## Goal
Turn the robot's per-row tomato counts into a harvest plan a Zimbabwean farm can act on, in English
(farm manager) and ChiShona (field workers), without inventing numbers or giving unsafe advice.

## Setup
- Endpoint: CAIMEx OpenAI-compatible API, model `caimex/auto` (served by `deepseek-v4-flash` in our tests).
- `temperature: 0.2` for consistent, grounded answers.
- Input: the scan telemetry JSON (per-row ripe / unripe / uncertain counts, yield, accuracy vs ground truth)
  plus an optional farmer question.
- Output: one JSON object (priority row, urgency, 20 kg crate estimate, summaries and actions in
  English and ChiShona, safety note).

## Iterations
1. **Grounding + JSON schema.** System prompt fixes the output schema and tells the model to use only
   numbers from the telemetry. First live test: valid JSON, correct priority row, sensible Shona.
2. **Problem found: advice on rows that were never scanned.** In an early integration test, rows 1 and 4
   held placeholder numbers while only rows 2 and 3 were live. The model recommended harvesting Row 4
   first, from placeholder data. Fix: the robot now reports `"scanned": true/false` per row, placeholder
   rows were removed, and the prompt says never to recommend a row that was not scanned.
3. **Honesty about accuracy.** Telemetry now includes `count_accuracy_pct` against simulator ground
   truth; the prompt asks the model to mention it and not overstate it.
4. **Off-topic and unsafe questions.** The prompt tells the model to decline unrelated or unsafe
   requests and to never recommend restricted pesticides.
5. **Validation and failsafe in code.** `web/caimex_client.py` strips accidental markdown fences, checks
   every field and type against the schema, and if the call fails or the JSON is invalid, a rule-based
   failsafe answers instead. The dashboard labels which one answered.

## Observed good behaviour
- When rows 2 and 3 returned zero fruit (robot had not driven yet), the model did not invent numbers;
  it said those rows should be re-scanned.
- Uncertain detections were consistently flagged for a human check.

## Evidence
Every analysed scan (telemetry + AI answer) is saved as JSON in `reports/`.
