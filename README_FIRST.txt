Palm Trimmer PlatformIO-ready firmware bundle

Unzip and copy the included `firmware/` folder into the root of your existing GitHub repository, beside `src/palm_trimmer_description/`.

In VS Code select File -> Open Folder -> <repo>/firmware .
Install PlatformIO IDE and a local GCC compiler (MSYS2 UCRT64 on Windows).
Open PlatformIO Core CLI and run `pio test -e native`.
The tests require no board. See firmware/README.md for full details.

This bundle is self-contained; it does not alter your live GitHub repository.
