# TRISHUL — rapid design of offshore tubular joints

Web version of TRISHUL (IIT Gandhinagar): FE-corrected stress concentration factors
(Gaussian-process models trained on ANSYS results) with API RP 2A-WSD 21st ed.
(Errata and Supplements 1–2) static strength and fatigue checks, for T/Y, X,
gapped K, overlapped K and KT joints.

## Use
- Online: open the GitHub Pages address of this repository.
- Offline: download the folder and double-click `index.html` (no installation, no internet needed).

## Files
| File | What it is |
|---|---|
| `index.html` | the app (interface) |
| `trishul_engine.js` | calculation engine (same results as the TRISHUL MATLAB engine: T/Y v3.5, multi-brace v4) |
| `trishul_models.js` | FE databases: 140 Gaussian-process models from 882 ANSYS models |
| `trishul_3d.js` | 3D joint view |
| `three.min.js`, `OrbitControls.js` | three.js r128 (MIT licence, © 2010–2021 three.js authors) for the 3D view |

## Author
Prathamesh, IIT Gandhinagar. Thesis supervisor: Prof. Srinivasan Chandrasekaran.
