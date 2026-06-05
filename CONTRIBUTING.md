# Contributing

This repository is a clean-room set of open GPL-3.0 Klipper modules that replace Creality's compiled `*.cpython-39.so` wrappers. The contribution rules below exist to keep it that way. Read `NOTICES.md` first for the license background.

## The one rule that cannot be broken: clean-room only

Never copy from Creality's binaries, decompiler output, or fork.

- Do not decompile a `.cpython-39.so` and paste the result, edited or not, into a module here.
- Do not copy code out of `CrealityOfficial/Hi_Klipper` or any Creality fork into this repository, with two stated exceptions covered in `NOTICES.md`: `io_remap.py`, which is Creality's already-open GPL-3.0 Python included with attribution, and the constant-level lineage in `auto_addr.py`. New contributions get no such exception.
- Write replacements from the behavioral specification: RS485 captures, observed runtime behavior, protocol decode documents, and the analysis on the project bus. Wire formats, register values, command codes, and timing constants are facts and may be used. Expression copied from a binary may not.
- If you have ever read decompiler output for the function you are about to write, say so in your pull request so a reviewer can check that what you wrote is a reimplementation and not a transcription.

A contribution that cannot show a clean-room path from spec to code will be rejected, regardless of whether it works.

## Developer Certificate of Origin (DCO), not a CLA

This project uses the Developer Certificate of Origin. There is no contributor license agreement and no copyright assignment. You keep your copyright; you certify the origin of your work.

Every commit must carry a `Signed-off-by` line with your real name and an email you can be reached at:

```
Signed-off-by: Your Name <you@example.com>
```

Add it automatically with:

```
git commit -s
```

By signing off you certify the Developer Certificate of Origin 1.1 (https://developercertificate.org/): that you wrote the change or have the right to submit it under the open-source license, and that you understand the contribution is public and recorded.

For this project, your sign-off also means: the change is your own clean-room work and does not contain code copied from a Creality binary or fork, except where this repository already documents such code in `NOTICES.md`.

Commits without a sign-off will be asked to amend before merge.

## License of contributions

Everything here is GPL-3.0-or-later, matching Klipper and matching the license Creality placed on the binaries. Submit your contribution under GPL-3.0-or-later. Each new file gets the SPDX line:

```
# SPDX-License-Identifier: GPL-3.0-or-later
```

Do not add code under a license incompatible with GPL-3.0. Do not relicense the attributed Creality code (`io_remap.py`) or strip its attribution.

## Module conventions

Each module maps to one Klipper `[section]` and follows mainline Klipper `extras` conventions.

- Name the file to match the config section it loads.
- Provide `load_config(config)` or `load_config_prefix(config)` as the section requires.
- Read configuration through the `config` object; do not parse `printer.cfg` yourself.
- Expose runtime state through `get_status(eventtime)` where a UI or macro needs it.
- Register G-code commands with `register_command` and a `desc`.
- Keep the file header honest about maturity. Use the same ladder the project bus uses: pre-alpha, alpha, beta, release-candidate, release. State what is confirmed on hardware and what is not.

## Do not block the reactor

This is the failure mode that has already cost this project two boot crashes, so it is a rule, not a suggestion.

- Do not perform blocking serial or bus I/O inside a `klippy:ready` handler. Mainline runs ready handlers under `assert_no_pause`, and a `completion.wait()` there raises `ReactorError` and crashes the boot. Defer bus I/O with `reactor.register_callback`.
- Do not call `completion.wait()` or any blocking wait on the reactor thread outside a context that permits it.
- On the Creality Hi, `/dev/ttyS5` has a single owner: `[serial_485 serial485]`. Do not open a second host-side owner of that port. Route bus traffic through the shared transport.

## Hardware claims and verification honesty

- Do not claim a module "works" without evidence. If you could not run it on hardware, say "applied, unverified; verify by X" and name the test.
- If a change touches probing, homing, or motor provisioning, it needs a supervised hardware shakedown before it is called deploy-safe. Offline validation is not the same as a hardware pass.
- Keep accuracy claims tied to a dataset or a capture file by path. A number with no backing file is not a result.

## Pull request checklist

Before you open a pull request, confirm:

- [ ] Commits are signed off (`git commit -s`).
- [ ] The change is clean-room: written from spec or capture, not from a binary or fork. If you read decompiler output, you said so.
- [ ] New files carry the SPDX `GPL-3.0-or-later` line.
- [ ] The module follows the `extras` conventions above (section name, `load_config`, `get_status`, G-code `desc`).
- [ ] No blocking bus I/O in a `klippy:ready` handler; no second owner of `/dev/ttyS5`.
- [ ] The header states honest maturity and what is verified on hardware versus not.
- [ ] Attribution for any Creality-authored or Creality-derived code is intact.

## A note on scope

This repository is developed locally and is not published by contributors. Publication is the maintainer's decision. Prepare your work, get it reviewed, and let the maintainer decide when and whether it ships.
