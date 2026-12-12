# Warhammer Storm · Motion 2.0

[Demoscene](https://github.com/labaznov?tab=repositories&q=topic%3Ademoscene) · [Storm](https://github.com/labaznov/warhammer-storm) · [Materials](https://github.com/labaznov/warhammer-storm-materials) · [Contacts](https://github.com/labaznov/warhammer-storm-contacts) · [Characters](https://github.com/labaznov/warhammer-storm-characters) · [Environment](https://github.com/labaznov/warhammer-storm-environment)

## Version 2.0

The arm path now fits two harmonics of the recorded shoulder, elbow and wrist motion across the seam of the stride. At the start of the run the arm swing blends in from rest. Wider hip and foot spacing make room for the articulated leg armour. The recorded stride and its original credit are unchanged.

Use one interval at a time for a continuous tracking shot. At 6.75 and 9.75 seconds the staging switches the formation for a new view. The runner index, length units and foot contact interface are unchanged.

Sample five runners driven by one recorded performance. The model transfers a human stride to a dressed skeleton and fits foot contact, the standard and the signal lamp. The example exports one stride as CSV at 120 Hz.

Include [shape.hpp](shape.hpp) and [motion.hpp](motion.hpp) in one translation unit. `Motion runner(seconds, index)` takes an absolute time in the interval 0–18 and a performer index from 0 to 4. Units are metres. Positive Y points up and the group moves towards positive Z. Read `runner.pelvis`, `body`, `face`, `shoulder`, `elbow`, `hand`, `knee`, `ankle` and `boot`. The two sides are indexed right then left. `strike(i)` returns seconds since contact in the spray window, or −1 outside it.

## Recorded motion

The source is [CMU Graphics Lab Motion Capture Database, subject 09, trial 01](https://mocap.cs.cmu.edu/search.php?subjectnumber=9). The [collection](https://mocap.cs.cmu.edu/) was supported by NSF EIA-0196217. The derived stride stores 90 samples of one recorded cycle at 120 Hz. The group shares that cycle with different offsets and tempos. The original measurements remain subject to CMU's terms.

Rendering needs only the baked [stride](stride.hpp). To regenerate it, put [09.asf](http://mocap.cs.cmu.edu/subjects/09/09.asf) and [09_01.amc](http://mocap.cs.cmu.edu/subjects/09/09_01.amc) in a local build directory and run `python capture.py` with NumPy installed from this checkout with an empty src directory. Copy src/stride.hpp back to the repository root after verifying the output.

## Run locally

Use a C++20 compiler. The example and regression checks run offline without a graphics driver. In a Visual Studio Developer Command Prompt run

```bat
cl /nologo /std:c++20 /EHsc /O2 example.cpp
example.exe
cl /nologo /std:c++20 /EHsc /O2 test.cpp
test.exe
```

With a Unix C++ compiler run

```sh
c++ -std=c++20 -O2 example.cpp -o example && ./example
c++ -std=c++20 -O2 test.cpp -o test && ./test
```

## License

[MIT](LICENSE) covers the original software. This independent demoscene project has no official affiliation with the owners of the fictional setting.
