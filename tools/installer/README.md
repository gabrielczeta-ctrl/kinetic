# The KINETIC setup program

A classic Windows installer (Inno Setup 6): one `KINETIC-<version>-setup.exe`,
for the current user, without administrator rights, in English and Spanish.

## Making a release

1. Install [Inno Setup](https://jrsoftware.org/isdl.php) 6.4 or newer (once),
   and Python with Pillow (`python -m pip install pillow`).
2. Publish the source of this version (`tools/public-branch.ps1`) and note its
   address and commit.
3. Make a fresh package in a folder nobody has played in:
   `powershell -File tools/package-kinetic.ps1 -Release -Out dist\release -SourceUrl <address> -SourceCommit <commit>`
4. Build the setup program:
   `powershell -File tools/build-installer.ps1 -Version 1.0.0-beta.1 -Package dist\release`
5. Install it, play for a minute, uninstall it. Then upload the `.exe` and the
   `.sha256` from `dist\installer`.

`build-installer.ps1` stops if the package holds a player's files, development
files, Morrowind's files, or this PC's user name and folders. `-CheckOnly` does
everything up to the compiler. `-LocalTest` makes a setup program for your own
PC from a package that is not ready to be passed on.

## Versions and channels

| Version | Channel | Default shortcut |
|---|---|---|
| `1.0.0-beta.1`, `1.0.0-rc.1` | beta | KINETIC beta |
| `1.0.0` | stable | KINETIC |
| any other label, such as `1.1.0-dev.3` | dev | KINETIC dev |

- A newer version updates the installed one of its own channel in place. The
  player's saves, settings, mod list and added files stay. An edited
  `ragdoll\ragdoll.cfg` is replaced, and the old one is kept as `ragdoll.cfg.old`.
- Files a newer version no longer ships are removed if the older setup program
  put them there (`setup\files.txt`) and nobody changed them.
- "Keep the installed version too" installs beside it, in `KINETIC-<version>`.
  Later versions update the first installation, not that one.
- The channels do not update each other: 1.0.0 does not replace 1.0.0-beta.1.

## Mod patches

`mod-patches.json` lists them. While the list is empty, the page says TBD. For
each patch, put its files in `patches\<id>\` and add:

```json
{
  "patches": [
    {
      "id": "some_mod",
      "name": "Some Mod",
      "text": { "en": "One sentence.", "es": "Una frase." },
      "content": ["some_mod_patch.omwscripts"]
    }
  ]
}
```

A ticked patch goes to `mod-patches\<id>` in the game's folder, and its `data=`
and `content=` lines go at the end of `mods.cfg`. `KINETIC-Mods.cmd` writes that
file again without them: run the setup program again after it.

## Without the wizard

`KINETIC-<version>-setup.exe /VERYSILENT /SUPPRESSMSGBOXES /MORROWIND="D:\Games\Morrowind\Data Files"`

`/DIR="..."` chooses the folder, `/KEEPOLD=1` keeps the installed version too, and
`/LOG` writes a log (there is always one in `%TEMP%`). A silent uninstall
(`unins000.exe /VERYSILENT`) keeps the saves and settings.

## Files

| File | What it is |
|---|---|
| `kinetic.iss` | the setup program |
| `text-en.iss`, `text-es.iss` | its texts |
| `licence-en.txt`, `licence-es.txt` | the lines above the GPL on the licence page |
| `mod-patches.json` | the mod patches |
| `make-art.py` | draws the pictures and the icon from the game's brass textures |
