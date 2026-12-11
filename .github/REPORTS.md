# Published test reports

Open the latest ROS2 Jazzy Build in **Actions** and follow **Open the latest
completed build report** in its summary. The link is read from the current
repository's GitHub Pages configuration; forks and custom domains use their
own configured address. The page identifies the source branch,
commit, run number, attempt, timestamps and build result. It contains the same
JUnit results from both `jazzy_build` and `gazebo_simulation`, with a summary
per job and all failure details rendered by junit2html. Identical tests run in
both jobs remain separate executions; one passing run cannot hide a failure
in the other job. Canonical CMake xUnit files are included once; CTest's
aggregate `Testing/*/Test.xml` is not counted again.
Standalone screenshots are embedded too, and all evidence remains downloadable.

Use **Download ZIP** on the page for a flat archive containing `report.html`,
JUnit XML, logs, original evidence and `publication.json`. The original Actions
artifact also remains available on the source build's **Artifacts** list.
The jobs upload `jazzy-build-results` and `gazebo-navigation-results`, even
when tests fail. The published ZIP includes the combined `junit.xml`, the
original `jazzy.junit.xml` and `gazebo.junit.xml`, individual package XML files,
and plain-text package logs. Missing job results create explicit failed cases.

The short GPS integration test contributes its own JUnit case to that same
combined report. Its static `<scenario>.svg` appears with the other evidence
images, while **GPS map replay** opens the embedded offline time-slider view.
Use **Download GPS replay** for the standalone HTML or **Download ZIP** for
all GPS traces, logs, static plots and the replay alongside the other tests.
A GPS timeout or missing result fails the combined report; it is not shown as
a passing or skipped test. Complete GPS routes remain opt-in.

Earlier builds remain available there for the configured artifact retention
period. The website itself retains the latest completed build only.

`.github/workflows/publish-report.yml` listens for completion of
`ROS2 Jazzy Build`, including failed and cancelled builds. A build without a
complete report publishes a diagnostic page and ZIP with source-build/log
links. Publishing never changes the source build's failed result. The Pages
workflow has its own status, so a publication failure is visible separately.

Publication uses the publisher from the default branch and reads artifacts as
data. It does not execute downloaded scripts. A shared concurrency group
serializes publications, and an obsolete build is skipped if a newer completed
build exists. GitHub Pages must use **GitHub Actions** as its publishing source;
the `github-pages` environment is used for deployment.

Each repository owner enables Pages independently in **Settings → Pages →
Build and deployment → Source: GitHub Actions**. The workflow never enables
Pages automatically in a fork or upstream repository. Without Pages, CI and
the original ZIP artifact remain available and website publication is skipped.

From a repository checkout, the GitHub CLI can show its configured URL:

```bash
gh api 'repos/{owner}/{repo}/pages' --jq .html_url
```

To republish the latest completed build, run **Publish test report** manually
from Actions and provide its numeric source run ID. The workflow file must be
present on the default branch for automatic `workflow_run` triggers.

Run the deterministic packaging checks locally:

```bash
python3 -m venv .report-tools
.report-tools/bin/pip install junit2html==31.1.4
.report-tools/bin/python -m unittest discover -s .github/scripts -p 'test_*report.py' -v
node --test .github/scripts/test_report_links.cjs
```
