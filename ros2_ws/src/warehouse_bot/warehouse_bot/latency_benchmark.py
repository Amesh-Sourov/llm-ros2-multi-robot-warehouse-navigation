#!/usr/bin/env python3
"""
latency_benchmark.py — measures round-trip latency of the natural-language
parsing call used by lot_input_bot1.py (Groq) and lot_input_bot3.py
(OpenRouter), and reports mean / std / N for each provider.

Sends the same fixed set of test commands, one at a time, N_RUNS times
per provider (so N below = number of individual requests timed, not
number of distinct phrases). Uses the exact SYSTEM_PROMPT, model, and
endpoint each bot uses, so the numbers reflect real bot latency.

Run:
    python3 latency_benchmark.py
"""

import json
import os
import statistics
import time
from dotenv import load_dotenv
import requests

# Load environment variables from .env file
load_dotenv()

# ---- hardcoded config (matches the bots' own keys) ----------------------
GROQ_API_KEY = os.getenv("GROQ_API_KEY")
GROQ_MODEL = "llama-3.1-8b-instant"
GROQ_URL = "https://api.groq.com/openai/v1/chat/completions"

OPENROUTER_API_KEY = os.getenv("OPENROUTER_API_KEY")
OPENROUTER_MODEL = "meta-llama/llama-3.1-8b-instruct"
OPENROUTER_URL = "https://openrouter.ai/api/v1/chat/completions"

SYSTEM_PROMPT = """
You convert natural language into robot navigation commands.

Valid destinations are:

red
green
blue
yellow
origin

Respond ONLY with a single destination, or a comma separated sequence.
Do not explain your answer. Do not include any extra text.
"""

TEST_COMMANDS = [
    "go to green",
    "take me to blue",
    "go home",
    "stop",
    "go to red then green then blue",
]

N_RUNS = 5  # requests per test command, per provider


def time_request(session, url, model, text):
    payload = {
        "model": model,
        "temperature": 0,
        "max_tokens": 20,
        "messages": [
            {"role": "system", "content": SYSTEM_PROMPT},
            {"role": "user", "content": text},
        ],
    }
    start = time.perf_counter()
    try:
        resp = session.post(url, data=json.dumps(payload), timeout=10)
        resp.raise_for_status()
        resp.json()  # force full body read, like the bots do
    except requests.RequestException as e:
        return None, str(e)
    elapsed = time.perf_counter() - start
    return elapsed, None


def benchmark(label, url, api_key, model, extra_headers=None):
    session = requests.Session()
    headers = {"Authorization": f"Bearer {api_key}", "Content-Type": "application/json"}
    if extra_headers:
        headers.update(extra_headers)
    session.headers.update(headers)

    latencies = []
    errors = 0
    for cmd in TEST_COMMANDS:
        for _ in range(N_RUNS):
            elapsed, err = time_request(session, url, model, cmd)
            if err is not None:
                errors += 1
                print(f"  [{label}] request failed for '{cmd}': {err}")
                continue
            latencies.append(elapsed)

    session.close()

    n = len(latencies)
    mean = statistics.mean(latencies) if n else float("nan")
    std = statistics.stdev(latencies) if n > 1 else 0.0

    print(f"\n== {label} ==")
    print(f"  N (successful requests): {n}")
    print(f"  errors: {errors}")
    print(f"  mean latency: {mean:.3f}s")
    print(f"  std latency:  {std:.3f}s")
    return {"label": label, "n": n, "errors": errors, "mean": mean, "std": std}


def main():
    results = []
    results.append(benchmark("bot1 / Groq", GROQ_URL, GROQ_API_KEY, GROQ_MODEL))
    results.append(benchmark(
        "bot3 / OpenRouter", OPENROUTER_URL, OPENROUTER_API_KEY, OPENROUTER_MODEL,
        extra_headers={"HTTP-Referer": "https://github.com/", "X-Title": "latency_benchmark"},
    ))

    print("\n== summary ==")
    for r in results:
        print(f"  {r['label']}: mean={r['mean']:.3f}s std={r['std']:.3f}s N={r['n']} errors={r['errors']}")


if __name__ == "__main__":
    main()
