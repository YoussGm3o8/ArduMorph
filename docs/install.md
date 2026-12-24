# Install

## Download the desktop app

Each release has a zip for Windows, Linux and macOS. The zip contains the app, a private Python and ArduMorph. You do not install anything else.

The first release is not published yet. Until then, use the command line install below.

1. Download `ardumorph-desktop-<system>.zip` from the [releases](https://github.com/YoussGm3o8/ArduMorph/releases).
2. Extract the full zip into a new folder. Do not move the app out of this folder: it uses the `python` folder next to it.
3. Start `ArduMorph`.

The app has no code signature. Windows and macOS show a warning at the first start.

The other parts of this page are for the command line and for developers.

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
uv sync --extra torch --extra sitl    # or: pip install ".[torch,sitl]"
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
