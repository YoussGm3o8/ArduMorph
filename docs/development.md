# Development

Run each command from the root of the checkout.

## Tests

Run all tests:

```
python -m pytest -q -n auto
```

`-n auto` runs one test process per CPU core (pytest-xdist, in the `dev` group). On an 8-core laptop the suite takes 4 minutes, not 10. Do not use `-n` with `-m sitl`: those tests share SITL instance numbers.

The tests of the vehicle script run it in Lua 5.3 inside Python (`lupa`, in the `dev` group). They need no Lua program.

The tests refuse to run when `ardumorph` is imported from another checkout. This happens when a virtual environment has an editable install of a different checkout. Run `python -m pytest` from the checkout, or set `PYTHONPATH` to its root. See `tests/conftest.py`.

## Lint

```
ruff check ardumorph tests bench
```

## Documentation

Build the site. The build fails on any broken link or warning.

```
uvx --with mkdocs-material mkdocs build --strict
```

## App tests

```
dotnet test app/tests
```

`EaseOfUseTests.cs` uses the app as a person does: real mouse and keyboard input on a rendered window, with the Python tuner. Only the flight controller is not real. It has three parts:

- **Journey**: from a parts list to an uploaded tune. The test has a budget of clicks and keys. It fails when a control is hidden, covered or disabled.
- **Speed**: the time from an edit to the new figures. The limit is 1 s.
- **Audit**: each tab, each type of row and six types of vehicle in two window sizes, light and dark. The audit finds small targets, low contrast, cut text, controls that touch or leave their panel, controls without a name and controls that the Tab key does not reach.

Set `ARDUMORPH_SHOTS` to a folder to get an image of each screen and the numbers in `ease-of-use.txt`. Look at the images after a change of the app: the audit does not find a wrong value or a bad layout.

## Golden snapshot

`tests/data/golden.json` holds the parameters and margins that `predict` gives for each example. `tests/test_golden.py` compares them with a small tolerance. Each processor must give the same tune: the last bits of the calculation differ, and the tuner removes them after each step (`GRID` in `tune.py`).

After a deliberate model change, write the snapshot again. Name the cases to update only those. Give the reason for each change in the pull request.

```
python bench/golden.py --update [names]
```

For a refactor or a speed-up, the output must not change. Write a full snapshot before and after the change, on one machine. Then compare the two files exactly.

```
python bench/golden.py before.json
python bench/golden.py after.json
python bench/golden.py --same before.json after.json
```

The comparison also prints the speed ratio.

## Comparison with eCalc

`bench/ecalc.py` compares the hover time, the thrust to weight and the currents of four examples with eCalc. The terms of eCalc do not allow automated calculations or copies of its results. Thus you type the values yourself, and the results stay on your computer.

1. Show the values to type:

```
python bench/ecalc.py sheet
```

2. Type them in [xcopterCalc](https://www.ecalc.ch/xcoptercalc.php), and write the results in `local/ecalc.toml`.
3. Show the comparison:

```
python bench/ecalc.py compare
```

The script marks each figure that is more than 15 % off. This is the accuracy that eCalc gives for itself. This is a check by hand: the test suite does not contain it.

## SITL tests

These tests fly short flights in ArduCopter and ArduPlane SITL. The default run skips them. CI runs them on every pull request.

Set `ARDUMORPH_SITL_BIN` to the `arducopter` binary. Then run:

```
pytest -m sitl
```

## SITL flight benchmark

`bench/flights.py` flies fixed sets of vehicles in SITL. It writes one JSON line for each flight to `OUT/flights.jsonl`. Run it in a Linux shell. On Windows, use WSL. Set `ARDUMORPH_SITL_BIN` to the `arducopter` binary.

```
python bench/flights.py --set smoke --plant calm --out runs/smoke
python bench/flights.py --table runs/smoke
```

Sets:

- `smoke`: `quad5`, `quad10` and `hexa15`. One seed in calm air takes less than 10 minutes on one core.
- `scorecard`: the five examples of section 1 of the results page.
- `random100`: the 100 random multirotors of section 1 (generator seed 12345).

Options:

- `--plant calm,gust`: `calm` has no gust. `gust` has the default gust of 0.05.
- `--method ardumorph,quicktune,autotune`: the firmware tuners start from the prop-size rules and tune at maximum mass.
- `--seeds 0,1,2`: one random plant for each seed.
- `--jobs K`: fly K flights at the same time. Job n uses SITL instance `--instance` plus n.
- `--vehicles a,b`: fly only these vehicles of the set.

The run is restartable. A flight is done when its row is in `flights.jsonl`. Start the same command again to skip the finished flights. A flight that stopped with an error that is not a refusal flies again.

`--table OUT` prints the summary for each plant and method: the number of flights that meet 45 deg and 6 dB, and the worst and median lowest margins. It also lists the spread of the lowest margins over the seeds of each vehicle. A vehicle marked FLAKY has seeds on both sides of a limit.

## Airfoil table

The table of NACA airfoils comes from XFOIL. A run takes about 20 minutes with 14 jobs. It is restartable.

```
XFOIL=/path/to/xfoil python bench/airfoils.py --jobs 12 --out runs/airfoils
```

## App size

Publish the app. Then give the publish folder to the size script. The script prints the total size and the eight largest files as a Markdown table.

```
python bench/app_size.py <publish dir>
```

Add `--budget FILE` to fail when the total is more than 10 % over `total_mb` in a JSON file. CI writes the table to the job summary of the `desktop` and `site` jobs.
