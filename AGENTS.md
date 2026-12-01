# Repository Guidelines

## Project Structure

This directory starts with this guide. When adding the first module, follow the chosen toolchain's standard layout and document where contributors can find source code, tests, and any required assets. Keep test fixtures with the tests that use them so the inputs and expected outputs can be reviewed together.

## Build, Test, and Run

Build, test, and run commands can be documented once the toolchain is in place. When introducing a command, record it in the root `README.md` along with its prerequisites and the directory it runs from. Verify setup and run instructions from a clean checkout before sharing them with contributors.

## Coding Style and Naming

Use the formatter and linter configured for the language when available. Follow nearby code for indentation, naming, and file organization. Name new modules after the behavior they own and keep formatting changes scoped to the code you touch.

## Testing

Use the project's test runner once one is configured. Name tests for the behavior they verify. For a bug fix, add a focused regression test when practical and include the verification command in the pull request.

## Commits and Pull Requests

Use short, imperative commit subjects, such as `Document local setup`. In pull requests, explain what changed and why, record the checks you ran, and link any related issue. Include screenshots when they help reviewers assess a visible change.
