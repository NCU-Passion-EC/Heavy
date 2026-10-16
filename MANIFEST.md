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

rm-common: b97457e6d499d2b8a51b057d1f1e61b26fe0ef5b