# Data schemas

JSON Schema (draft 2020-12) for the files the launcher and the sim exchange. All values are SI.

| Schema | File | Written by | Read by |
|---|---|---|---|
| `mission.schema.json` | `data/missions/*.json` | hand | launcher (browser), sim (`--mission=`) |
| `settings.schema.json` | `~/.config/harddeck/settings.json` | launcher | sim (`--config=`) |
| `results.schema.json` | `~/.local/share/harddeck/results/*.json` | sim | launcher (results page) |

Paths follow XDG (`$XDG_CONFIG_HOME`, `$XDG_DATA_HOME`). Every file carries `schema_version`; bump it on breaking changes.

Validate: `check-jsonschema --schemafile docs/schemas/mission.schema.json data/missions/*.json`
