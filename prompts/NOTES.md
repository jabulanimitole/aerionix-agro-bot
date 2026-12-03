# CAIMEx Prompt Design & Reliability Notes — Aerionix Agro-Bot

## 1. Objective
Convert raw autonomous robot row-scouting telemetry (ripe, unripe, and uncertain tomato counts) into grounded, bilingual (English & ChiShona) harvest logistics for Zimbabwean farmers without hallucinating crop numbers or prescribing restricted agrochemicals.

## 2. Prompt Iterations & Fixes
- **Iteration 1 (Free-text summary):** Asked CAIMEx for general advice. *Failure:* Model occasionally wrote conversational prose instead of parseable JSON, breaking the dashboard cards.
- **Iteration 2 (Strict JSON Schema + Grounding Rules):** Added explicit JSON schema (`priority_row`, `harvest_urgency`, `estimated_crates_20kg`, `summary_en`, `summary_sn`, `action_items_en`, `action_items_sn`, `safety_note`) and set `temperature: 0.2`.
- **Iteration 3 (Markdown Fence Stripping + Deterministic Fallback):** Added server-side fence stripping in `web/caimex_client.py` plus a local deterministic fallback if network latency spikes, ensuring 100% uptime during live judging.
