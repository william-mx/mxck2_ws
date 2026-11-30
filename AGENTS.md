# Orin workspace agent instructions

For setup, sensor operation and package development, use
[mxck-development](.agents/skills/mxck-development/SKILL.md). It maps packages,
topics, launch commands and optional hardware. Canonical skills live in
`.agents/skills/`; Claude Code uses relative links under `.claude/skills/`.

Read the current source and diff before changing packages. Keep changes small;
use existing launches and scripts. Three `src/` directories are independent Git
submodules: publish their changes before updating parent gitlinks. Keep vendor
drivers in the Docker image and generated builds, credentials and car settings
out of Git. Starting a control launch can move steering/motors; a build or shell
must never implicitly start it. Cars may have 6-axis or 9-axis IMUs and may lack
lights; do not make those optional devices prerequisites for unrelated work.
