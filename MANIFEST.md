# Dependency Lock

This file and the Git Submodule lock the shared dependency version.
CI verifies that the Gitlink, checked-out submodule, and this manifest match.

| Dependency | Path | Source | Policy |
| --- | --- | --- | --- |
| rm-common | `external/rm-common` | `https://github.com/NCU-Passion-EC/rm-common.git` | Explicit commit or tag |

Update the lock with:

```powershell
.\ci\update-rm-common.ps1 -Ref v0.1.0
```

An upgrade commit must contain both the `external/rm-common` Gitlink and this
manifest change. Never update only one of them.

rm-common: 8ca6ea3d4701b59721bdf6f8c7d0e30d6b9133c3