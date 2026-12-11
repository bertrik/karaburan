const assert = require('node:assert/strict');
const {test} = require('node:test');
const {getPagesUrl, writeReportLinks} = require('./report_links.cjs');

function fixture(url, status) {
  let document = '';
  let requestedRepo;
  const warnings = [];
  const repo = {owner: 'upstream-organisation', repo: 'navigation'};
  return {
    repo,
    github: {rest: {repos: {getPages: async actual => {
      requestedRepo = actual;
      if (status) throw Object.assign(new Error('Pages unavailable'), {status});
      return {data: {html_url: url}};
    }}}},
    context: {repo, serverUrl: 'https://github.example.org', runId: 123},
    core: {
      warning: message => warnings.push(message),
      summary: {addRaw(text) {document += text; return this;}, async write() {}},
    },
    result: () => ({document, requestedRepo, warnings}),
  };
}

test('a different repository uses its configured Pages URL and own artifact link', async () => {
  const setup = fixture('https://upstream-organisation.github.io/navigation/');
  await writeReportLinks(setup);
  const result = setup.result();
  assert.deepEqual(result.requestedRepo, setup.repo);
  assert.match(result.document, /https:\/\/upstream-organisation.github.io\/navigation\//);
  assert.match(result.document, /https:\/\/github.example.org\/upstream-organisation\/navigation\/actions\/runs\/123/);
});

test('custom domain is kept exactly as returned by the Pages API', async () => {
  const setup = fixture('https://reports.example.net/boat/');
  await writeReportLinks(setup);
  assert.match(setup.result().document, /https:\/\/reports.example.net\/boat\//);
  assert.doesNotMatch(setup.result().document, /github\.io/);
});

for (const status of [403, 404]) {
  test(`Pages unavailable (${status}) keeps the artifact link without failing CI`, async () => {
    const setup = fixture(null, status);
    assert.equal(await getPagesUrl(setup), null);
    await writeReportLinks(setup);
    assert.match(setup.result().document, /No Pages URL is available/);
    assert.match(setup.result().document, /\/navigation\/actions\/runs\/123/);
    assert.doesNotMatch(setup.result().document, /Open the latest completed/);
  });
}

test('temporary API errors remain visible to the publisher but do not break a summary', async () => {
  const setup = fixture(null, 503);
  await assert.rejects(getPagesUrl(setup), {status: 503});
  await writeReportLinks(setup);
  assert.equal(setup.result().warnings.length, 1);
  assert.match(setup.result().document, /Artifacts/);
});
