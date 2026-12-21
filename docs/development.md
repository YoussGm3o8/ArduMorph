# Development

Run each command from the root of the checkout.

## Tests

Run all tests:

```
python -m pytest -q
```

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

## Golden snapshot

`tests/data/golden.json` holds the parameters and margins that `predict` gives for each example. `tests/test_golden.py` compares them with a small tolerance.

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

## SITL tests

These tests fly short flights in ArduCopter and ArduPlane SITL. The default run skips them. CI runs them on every pull request.

Set `ARDUMORPH_SITL_BIN` to the `arducopter` binary. Then run:

```
pytest -m sitl
```

## App size

Publish the app. Then give the publish folder to the size script. The script prints the total size and the eight largest files as a Markdown table.

```
python bench/app_size.py <publish dir>
```

Add `--budget FILE` to fail when the total is more than 10 % over `total_mb` in a JSON file. CI writes the table to the job summary of the `desktop` and `site` jobs.
