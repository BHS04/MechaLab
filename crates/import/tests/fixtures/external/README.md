# External STEP acceptance fixture

## BaseTop.step

- Original project: [AngelLM/Thor](https://github.com/AngelLM/Thor)
- Original path: `step/BaseTop.step`
- Source revision: `286b081fe6f056d87c379b884781ef77ff6a0159`
- Authoring/export metadata: FreeCAD, Open CASCADE STEP processor 7.5
- License: [Creative Commons Attribution-ShareAlike 4.0 International](https://creativecommons.org/licenses/by-sa/4.0/)
- Source project license statement: the Thor README says all source files are published under CC-BY-SA-4.0.

This is an independently authored, single-part FreeCAD STEP file. It supplements MechaLab's generated OCCT round-trip fixture; it is not a comprehensive interoperability suite and it does not prove compatibility with every FreeCAD or OCCT version.

The file is retained unmodified for regression testing. Re-distribution of this fixture remains subject to CC BY-SA 4.0 and its attribution/share-alike conditions. The MechaLab source code license does not replace the fixture's separate license.

## sensor-assembly.step

- Original project: [joshhead/fsr-dance-pad](https://github.com/joshhead/fsr-dance-pad)
- Original path: `step/sensor-assembly.step`
- Source revision: `a04a0a1f9b084aff45ce4c664acf711d420e6caf`
- Upstream blob SHA-1: `f06267fb2a0279b492b55302b9527ddd1724ad88`
- File size: 599,963 bytes
- Format/schema: STEP AP214
- Header exporter: Autodesk Translation Framework v11.17.0.187
- Project context: the upstream FreeCAD model README identifies this file as an exported copy of the assembly.
- License: MIT, copyright (c) 2023 Josh Headapohl; see the upstream repository's `LICENSE`.

The file contains 10 product definitions, nine `NEXT_ASSEMBLY_USAGE_OCCURRENCE` relationships and nine placement transformations. It exercises a non-synthetic product hierarchy and placement graph from a published FreeCAD project. The STEP header's exporter field is preserved above rather than attributing the translation process to FreeCAD itself.
