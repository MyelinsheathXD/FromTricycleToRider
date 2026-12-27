# Saving your GIF screenshots

The landing page (`docs/index.html`) expects three GIF files in `docs/assets/`.
Save them with **exactly** these filenames:

| Your GIF | Save as |
|---|---|
| Humanoid riding upright on bicycle (blue grid) | `docs/assets/screenshot-t6-riding.gif` |
| Bicycle balance / fallen / perturbation | `docs/assets/screenshot-t2-balance.gif` |
| Humanoid standing — motion tracking | `docs/assets/screenshot-t4-mocap.gif` |

Once saved, refresh the page — no HTML edits needed.

## Quick rename in PowerShell

If you saved them with generic names, run from the repo root:

```powershell
Rename-Item "docs\assets\YOUR_T6_FILE.gif"  "screenshot-t6-riding.gif"
Rename-Item "docs\assets\YOUR_T2_FILE.gif"  "screenshot-t2-balance.gif"
Rename-Item "docs\assets\YOUR_T4_FILE.gif"  "screenshot-t4-mocap.gif"
```
