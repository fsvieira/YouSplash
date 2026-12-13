# AGENTS.md — YouSplash

## Language rule

Code, comments, docstrings, technical documentation, commit messages must be in **English**.

## Exception:
AI-generated responses.

## Exception: user-facing translation/localization strings

Strings that mirror the application UI or serve as user-facing localization/translation content are intentionally kept in their original language and must **not** be "corrected" to English.

For example, `README.md`'s Controls section contains Portuguese UI labels that match the app UI and are left as-is:

- `Ficheiro → Novo projecto`
- `Tamanho`, `Dureza`, `Alfa`
- `Profundidade`
- `Preenchimento`
- `Densidade`
- `Fluxo`
- `Relevo`
- `Cola em profundidade`

These are translations/localization strings, not documentation prose, and fall under the exception above.

## Scope

- Source code (`.cpp`, `.hpp`, shaders): English comments and identifiers.
- Documentation (`.md`): English prose.
- Commit messages: English.
- AI responses: English.
