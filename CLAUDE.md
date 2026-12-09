# Working rules for this repository

These rules apply to every change, whoever (or whatever) makes it, including AI coding assistants.
The idea: an assistant can write the code, but the owner is responsible for the system.

## Always

- **Secrets:** never commit passwords, WiFi credentials, API keys, tokens or private keys. Read them from environment variables or a git-ignored file (for example `.env` or `secrets.h`) and commit only an example file with placeholders.
- **Review first:** make changes on a branch and open a pull request. Never push straight to `main`.
- **Test:** run the existing tests (or compile the sketch) before saying a change is done, and add a test for any bug you fix.
- **Dependencies:** add only well-known packages, and keep them up to date (Dependabot is set up for this).
- **Inputs:** treat everything from users, the network, serial ports and sensors as untrusted; validate it.

## Checklist for this project (scripts / notebooks)

| Area | What to check |
|---|---|
| Secrets | Read keys from environment variables; clear notebook outputs that show tokens or personal data before committing. |
| Security | Never use `eval` on input; don't unpickle files from unknown sources. |
| Testing | Add a small test or example run for each script so it can be checked quickly. |
