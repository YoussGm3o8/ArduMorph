# Install

## Python package

You need Python 3.11 or later. The command line and the desktop app use this package.

```
pip install "ardumorph @ git+https://github.com/YoussGm3o8/ArduMorph"
```

The training of the model also needs PyTorch:

```
pip install "ardumorph[torch] @ git+https://github.com/YoussGm3o8/ArduMorph"
```

To install a release, download the `.whl` file from [Releases](https://github.com/YoussGm3o8/ArduMorph/releases). Then install it:

```
pip install ardumorph-0.1.0b1-py3-none-any.whl
```

Make sure that the command works:

```
ardumorph --help
```

## Browser app

Open [the browser app](https://youssgm3o8.github.io/ArduMorph/app/). You install nothing.
The first start downloads Python (Pyodide) and takes approximately 20 seconds.

The browser app does not tune vehicles with a wing and does not train the model. Use the desktop app or the command line for these.

## Desktop app

The desktop app runs on Windows and Linux. It needs the Python package.

1. Install the Python package (see above).
2. Download `ardumorph-desktop-win-x64.zip` or `ardumorph-desktop-linux-x64.zip` from [Releases](https://github.com/YoussGm3o8/ArduMorph/releases).
3. Unzip the file.
4. Start `ArduMorph.exe` (Windows) or `ArduMorph` (Linux).

The app runs `python -m ardumorph.app` (`python3` on Linux).
If the app shows "The tuner did not run", set `ARDUMORPH_PYTHON` to the Python that has the package:

```
set ARDUMORPH_PYTHON=C:\path\to\python.exe
```

To start the app from the source, install the .NET 10 SDK. Then run:

```
dotnet run --project app/desktop
```

To build the browser app, install the `wasm-tools` workload once, then publish:

```
dotnet workload install wasm-tools
dotnet publish app/browser -c Release
```

Serve `app/browser/bin/Release/net10.0-browser/publish/wwwroot` with a web server.

## Flight controller

- ArduCopter 4.7 for a multirotor, or ArduPlane 4.7 for a vehicle with a wing.
- Lua scripting. The parameter file sets `SCR_ENABLE` to 1.
- An SD card for the script and the logs.

## SITL (optional)

The `sitl` and `view` commands and the SITL tests fly ArduPilot 4.7.3 SITL with the ArduMorph physics model.

1. Build ArduCopter (and ArduPlane, for a wing) SITL at the tag `Copter-4.7.3`:

    ```
    git clone --branch Copter-4.7.3 --recurse-submodules https://github.com/ArduPilot/ardupilot.git
    cd ardupilot
    ./waf configure --board sitl
    ./waf copter plane
    ```

2. Set `ARDUMORPH_SITL_BIN` to `ardupilot/build/sitl/bin/arducopter`.
   The `arduplane` binary must be in the same folder.

The `view` command also needs Gazebo. Refer to [Watch a flight in Gazebo](gazebo.md).
