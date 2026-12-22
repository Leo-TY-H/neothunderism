# neothunderism algorithms

War Thunder's flight and missile mechanics, as calculated by [neothunderism](https://neothunderism.pages.dev). The site runs compiled Cython and C++ versions; these are the readable Python originals they were ported from. The compiled chart solver has some extra search steps that are not here. Published for reading; it does not run on its own. Addresses in comments refer to the game's `aces.exe`.

| Folder | Mechanics |
|---|---|
| `aerodynamics` | wing, tail and fuselage polars, Mach effects, flaps, sweep, forces and moments |
| `controls` | control surfaces, trim, the Instructor |
| `mass` | mass, inertia, fuel |
| `engines` | piston, jet, turboprop and rocket engines, over-rev, overheating |
| `propeller` | blade forces, governor, pitch, wake |
| `limits` | wing breaking load, speed limits, pitch response |
| `solver` | trimmed flight, turn envelope, SEP curves |
| `missiles` | motor, aerodynamics, guidance, seekers, launch envelope |
