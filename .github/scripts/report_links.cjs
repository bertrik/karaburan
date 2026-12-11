/* Resolve report links from the current repository's actual Pages settings. */

async function getPagesUrl({github, repo}) {
  try {
    const {data} = await github.rest.repos.getPages(repo);
    return data.html_url || null;
  } catch (error) {
    if ([403, 404].includes(error.status)) return null;
    throw error;
  }
}

async function writeReportLinks({github, context, core}) {
  const runUrl = `${context.serverUrl}/${context.repo.owner}/${context.repo.repo}/actions/runs/${context.runId}`;
  let pagesUrl = null;
  try {
    pagesUrl = await getPagesUrl({github, repo: context.repo});
  } catch (error) {
    core.warning(`Could not read the Pages URL: ${error.message}`);
  }
  const lines = ['## Test report', ''];
  if (pagesUrl) {
    lines.push(`[Open the latest completed build report](${pagesUrl})`, '',
      'The page is updated after this build completes. Check its branch, commit and build number.');
  } else {
    lines.push('No Pages URL is available for this repository. The report remains downloadable under Artifacts.');
  }
  lines.push('', `[Download this build's report ZIP under Artifacts](${runUrl})`);
  await core.summary.addRaw(lines.join('\n') + '\n').write();
}

module.exports = {getPagesUrl, writeReportLinks};
