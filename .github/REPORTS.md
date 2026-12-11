# Published test reports

The latest completed ROS2 Jazzy Build report is available at
<https://mleegwt.github.io/karaburan/>. The page identifies the source branch,
commit, run number, attempt, timestamps and build result. It contains the same
JUnit report and evidence as the build's `gazebo-navigation-results` artifact.
Standalone screenshots are embedded too, and all evidence remains downloadable.

Use **Download ZIP** on the page for a flat archive containing `report.html`,
JUnit XML, logs, original evidence and `publication.json`. The original Actions
artifact also remains available on the source build's **Artifacts** list.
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

To republish the latest completed build, run **Publish test report** manually
from Actions and provide its numeric source run ID. The workflow file must be
present on the default branch for automatic `workflow_run` triggers.

Run the deterministic packaging checks locally:

```bash
python3 -m unittest discover -s .github/scripts -p 'test_prepare_pages_report.py' -v
```
