"""Rebuild the results section of README.md from results/*.json.

  python scripts/make_readme_tables.py            rewrite the tables
  python scripts/make_readme_tables.py --check    exit 1 if the README is out of date
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from scripts.common import ROOT, read_json

BEGIN, END = "<!-- results:begin -->", "<!-- results:end -->"


def table(header: list[str], rows: list[list[str]]) -> str:
    lines = [header, ["---"] * len(header), *rows]
    return "\n".join("| " + " | ".join(r) + " |" for r in lines)


def build() -> str:
    names = ("pdg_solve", "dispersion", "energy", "tests", "mission", "guidance_tradeoffs")
    solve, disp, energy, tests, mission, trade = (read_json(f"{n}.json") for n in names)
    mc = solve["machine"]
    main = table(["Benchmark", "Result"], [
        [f"PDG solve time, {solve['nodes']} nodes, {solve['solver']}",
         f"{solve['feasible_median_ms']:.1f} ms median, {solve['feasible_p95_ms']:.1f} ms p95 over the "
         f"{solve['feasible']} feasible of {solve['n']} solves ({solve['median_ms']:.1f} ms median, "
         f"{solve['max_ms']:.1f} ms max over all {solve['n']})"],
        [f"{disp['cases']} dispersed closed-loop landings",
         f"{disp['within_1m_pct']:.1f}% within 1 m, miss p95 {disp['miss_p95_m']:.2f} m, "
         f"max {disp['miss_max_m']:.2f} m"],
        ["Touchdown speed, same cases",
         f"p95 {disp['touchdown_p95_mps']:.2f} m/s, max {disp['touchdown_max_mps']:.2f} m/s, "
         f"{disp['touchdown_under_2mps_pct']:.1f}% under 2 m/s"],
        ["Propellant and guidance, same cases",
         f"fuel p99 {disp['fuel_p99_kg']:.0f} kg, {disp['out_of_propellant_cases']} out of propellant, "
         f"{disp['cases_with_a_failed_cycle']} cases had at least one guidance cycle with no new plan"],
        ["Largest thrust-direction step, same cases",
         f"p95 {disp['max_turn_p95_deg']:.1f} deg, max {disp['max_turn_max_deg']:.1f} deg"],
        [f"Two-body energy drift, {energy['orbits']} orbits, dt = {energy['dt_s']:.0f} s",
         f"{energy['max_relative_energy_drift']:.1e} relative"],
        ["Test suite", f"{tests['passed']} passed, {tests['failed'] + tests['errors']} failed"],
    ])
    events = table(["Event", "Time (s)", "Altitude (km)", "Air speed (m/s)", "Mass (t)"], [
        [e["event"], f"{e['t_s']:.1f}", f"{abs(e['altitude_m']) / 1000:.2f}", f"{e['air_speed_mps']:.0f}",
         f"{e['mass_kg'] / 1000:.1f}"] for e in mission["events"]])
    p = mission["propellant_kg"]
    facts = table(["Nominal mission", "Value"], [
        ["Ascent max-Q", f"{mission['ascent_max_q_pa'] / 1000:.0f} kPa"],
        ["Entry max-Q, engines off", f"{mission['entry_max_q_without_burn_pa'] / 1000:.0f} kPa"],
        ["Entry max-Q, with entry burn", f"{mission['entry_max_q_with_burn_pa'] / 1000:.0f} kPa "
         f"(limit {mission['entry_q_limit_pa'] / 1000:.0f} kPa)"],
        ["Booster propellant: boostback, entry, landing, left",
         f"{p['boostback'] / 1000:.1f} t, {p['entry'] / 1000:.1f} t, {p['landing'] / 1000:.1f} t, "
         f"{mission['propellant_left_kg'] / 1000:.1f} t"],
        ["Landing miss and touchdown speed",
         f"{100 * mission['landing_miss_m']:.1f} cm, {mission['touchdown_speed_mps']:.2f} m/s "
         "(no wind, no dispersions)"],
    ])
    drag = table(["Start", "Drag level", "Planner", "Open-loop miss (m)", "Closed-loop fuel (kg)",
                  "Closed-loop miss (m)", "Touchdown (m/s)"], [
        [r["start"], f"{r['drag_level']:.1f}", r["planner"], f"{r['open_loop_position_error_m']:.1f}",
         f"{r['closed_loop_fuel_kg']:.0f}", f"{r['closed_loop_miss_m']:.2f}",
         f"{r['closed_loop_touchdown_mps']:.2f}"] for r in trade["drag_study"] if r["feasible"]])
    sweep = table(["Rate (Hz)", "Gate (m)", "Within 1 m (%)", "Miss p95 (m)", "Touchdown p95 (m/s)",
                   "Mean fuel (kg)", "Out of propellant", "Solves per flight second"], [
        [f"{r['rate_hz']:.0f}", f"{r['gate_m']:g}", f"{r['within_1m_pct']:.1f}", f"{r['miss_p95_m']:.2f}",
         f"{r['touchdown_p95_mps']:.2f}", f"{r['fuel_mean_kg']:.0f}", str(r["out_of_propellant"]),
         f"{r['solves_per_flight_second']:.1f}"] for r in trade["sweep"]])
    times = table(["Planner and start", "Median plan time (ms)"],
                  [[k, f"{v:.1f}"] for k, v in trade["plan_time_median_ms"].items()])
    return "\n\n".join([
        f"Measured on {mc['cpu']}, {mc['cores']} cores, Python {mc['python']}. "
        "This section is generated from `results/*.json`. Do not edit it by hand.",
        main, "### Nominal mission", events, facts,
        "### Planning with and without drag", drag, times,
        f"### Guidance rate and gate height\n\n{trade['sweep'][0]['cases']} dispersed landings per row.",
        sweep])


def main() -> None:
    path = os.path.join(ROOT, "README.md")
    with open(path) as fh:
        old = fh.read()
    head, rest = old.split(BEGIN)
    new = f"{head}{BEGIN}\n{build()}\n{END}{rest.split(END)[1]}"
    if "--check" in sys.argv:
        sys.exit(0 if new == old else "README results are out of date: run make tables")
    with open(path, "w") as fh:
        fh.write(new)


if __name__ == "__main__":
    main()
