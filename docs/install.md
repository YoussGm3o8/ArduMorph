# Install

## Requirements

- Python 3.11 or newer
- `uv` (recommended) or `pip`
- .NET 10 SDK (only for the desktop or browser UI)

## CLI and Python package

Install from a local clone with `uv`:

```sh
git clone https://github.com/YoussGm3o8/ArduMorph
cd ArduMorph
uv sync
```

Verify the installation:

```sh
uv run ardumorph --help
```

To install PyTorch for surrogate model training or `pymavlink` for SITL/Gazebo verification:

```sh
uv sync --extra torch
uv sync --extra sitl    # or: pip install 'ardumorph[sitl]'
```

To use ArduMorph from an AI agent, refer to [`ardumorph mcp`](commands.md#mcp).

## Desktop app

Ensure Python 3.11+ and ArduMorph are on `PATH`, then build or run the Avalonia desktop app:

```sh
dotnet run --project app/desktop
```

Create a single-file desktop binary:

```sh
dotnet publish app/desktop -c Release
```

## Browser app

Publish the WebAssembly build (Pyodide runs ArduMorph inside the browser):

```sh
dotnet publish app/browser -c Release
```

Serve `app/browser/bin/Release/net10.0-browser/publish/wwwroot` over HTTP or HTTPS.

## Documentation site

Build the static documentation locally:

```sh
uvx --with mkdocs-material mkdocs build --strict
```
