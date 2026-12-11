"""Publish a build's existing report and evidence without running artifact code."""

import argparse
import base64
from copy import deepcopy
from datetime import datetime
import hashlib
import html
import json
from pathlib import Path
import re
import shutil
from urllib.parse import quote
import xml.etree.ElementTree as ET
from zipfile import ZIP_DEFLATED, ZipFile


IMAGE_TYPES = {'.svg': 'image/svg+xml', '.png': 'image/png', '.jpg': 'image/jpeg',
               '.jpeg': 'image/jpeg', '.webp': 'image/webp'}
RESERVED = {'index.html', 'build.json', 'publication.json'}


def sha256(data):
    return hashlib.sha256(data).hexdigest()


def test_counts(path):
    cases = list(ET.parse(path).getroot().iter('testcase'))
    if not cases:
        raise ValueError('The combined JUnit file contains no test cases')
    failed = sum(c.find('failure') is not None or c.find('error') is not None for c in cases)
    skipped = sum(c.find('skipped') is not None for c in cases)
    return {'total': len(cases), 'passed': len(cases) - failed - skipped,
            'failed': failed, 'skipped': skipped}


def embed_evidence(document, files):
    """Keep embedded figures and also include any standalone screenshots."""
    embedded = set()
    for data in re.findall(r'data:image/[\w.+-]+;base64,([A-Za-z0-9+/=]+)', document):
        embedded.add(sha256(base64.b64decode(data, validate=True)))
    cards = []
    for path in files:
        mime = IMAGE_TYPES.get(path.suffix.lower())
        if not mime or sha256(path.read_bytes()) in embedded:
            continue
        encoded = base64.b64encode(path.read_bytes()).decode('ascii')
        cards.append(f'<figure><figcaption>{html.escape(path.name)}</figcaption>'
                     f'<img style="max-width:100%;height:auto" alt="{html.escape(path.name)}" '
                     f'src="data:{mime};base64,{encoded}"></figure>')
    if not cards:
        return document
    section = ('<section id="additional-evidence"><h2>Additional evidence images</h2>'
               + ''.join(cards) + '</section>')
    return insert_before_body_end(document, section)


def insert_before_body_end(document, content):
    position = document.lower().rfind('</body>')
    if position < 0:
        return document + content
    return document[:position] + content + document[position:]


def standalone_page(title, text):
    return ('<!doctype html><html lang="en"><head><meta charset="utf-8">'
            '<meta name="viewport" content="width=device-width,initial-scale=1">'
            f'<title>{html.escape(title)}</title></head><body>'
            f'<h1>{html.escape(title)}</h1><p>{html.escape(text)}</p></body></html>')


def flat_files(directory):
    files = sorted(directory.iterdir()) if directory.is_dir() else []
    if any(p.is_symlink() or not p.is_file() for p in files):
        raise ValueError('The report must contain regular files in one flat directory')
    if any(p.name in RESERVED or p.suffix.lower() == '.zip' for p in files):
        raise ValueError('The artifact contains a reserved publication filename')
    return files


def combine_jobs(report_dir, jazzy_dir, output):
    """Keep independent executions separate, including identical test names."""
    from junit2htmlreport.runner import run as render_junit

    merged = ET.Element('testsuites', name='Karaburan CI')
    reports = {}
    state = 'ready'
    for job, directory, source_name, retained_name in (
            ('jazzy_build', jazzy_dir, 'jazzy.junit.xml', 'jazzy.junit.xml'),
            ('gazebo_simulation', report_dir, 'junit.xml', 'gazebo.junit.xml')):
        for path in flat_files(directory):
            if path.name == 'report.html':
                continue
            name = retained_name if path.name == source_name else path.name
            target = output / name
            if target.exists():
                raise ValueError(f'Artifact filename collision: {name}')
            shutil.copyfile(path, target)
        suite = ET.SubElement(merged, 'testsuite', name=job)
        try:
            original = ET.parse(directory / source_name).getroot()
            cases = list(original.iter('testcase'))
            if not cases:
                raise ValueError('No JUnit test cases found')
            for case in cases:
                copied = deepcopy(case)
                copied.set('classname', f'{job}.{case.get("classname", "tests")}')
                suite.append(copied)
        except (OSError, ValueError, ET.ParseError) as error:
            state = 'incomplete'
            case = ET.SubElement(suite, 'testcase', classname=f'{job}.artifacts',
                                 name='junit_results_created')
            ET.SubElement(case, 'failure', message=f'Missing or invalid {job} results').text = (
                f'{job} did not provide complete JUnit results: {error}. '
                'Inspect the source build and job logs.')
        cases = list(suite)
        failed = sum(c.find('failure') is not None or c.find('error') is not None for c in cases)
        skipped = sum(c.find('skipped') is not None for c in cases)
        suite.set('tests', str(len(cases)))
        suite.set('failures', str(sum(c.find('failure') is not None for c in cases)))
        suite.set('errors', str(sum(c.find('error') is not None for c in cases)))
        suite.set('skipped', str(skipped))
        suite.set('time', str(sum(float(c.get('time') or 0) for c in cases)))
        reports[job] = {'total': len(cases), 'passed': len(cases) - failed - skipped,
                        'failed': failed, 'skipped': skipped}
    ET.ElementTree(merged).write(output / 'junit.xml', encoding='utf-8', xml_declaration=True)
    render_junit([str(output / 'junit.xml'), str(output / 'report.html')])
    return ((output / 'report.html').read_text(encoding='utf-8'),
            test_counts(output / 'junit.xml'), state, reports)


def prepare(report_dir, output, run, jazzy_report_dir=None):
    if output.exists() and any(output.iterdir()):
        raise ValueError('Publication output must be empty')
    output.mkdir(parents=True, exist_ok=True)
    counts = None
    state = 'ready'
    if jazzy_report_dir is not None:
        document, counts, state, job_reports = combine_jobs(report_dir, jazzy_report_dir, output)
        files = sorted(output.iterdir())
    else:
        files = flat_files(report_dir)
        try:
            document = (report_dir / 'report.html').read_text(encoding='utf-8')
            if not re.search(r'<body\b', document, re.IGNORECASE):
                raise ValueError('The report HTML has no body')
            counts = test_counts(report_dir / 'junit.xml')
        except (OSError, ValueError, ET.ParseError) as error:
            state = 'missing' if not files else 'invalid'
            document = standalone_page(
                'Test report unavailable',
                f'This build did not produce a complete test report: {error}. '
                'Inspect the source build and job logs below.')
        for path in files:
            shutil.copyfile(path, output / path.name)
        job_reports = {'gazebo_simulation': counts} if counts else {}
    document = embed_evidence(document, files)
    # Combining CI jobs regenerates HTML from JUnit, so reattach the standalone
    # replay copied from the Gazebo artifact instead of losing its player.
    replay_path = output / 'gps-replay.html'
    if replay_path.is_file() and 'id="gps-replay"' not in document:
        replay = html.escape(replay_path.read_text(encoding='utf-8'), quote=True)
        document = insert_before_body_end(document, (
            '<section id="gps-replay"><h1>GPS map replay</h1>'
            '<p><a download href="gps-replay.html">Download standalone HTML replay</a></p>'
            f'<iframe title="GPS map replay" srcdoc="{replay}" '
            'style="width:100%;height:1150px;border:0"></iframe></section>'))
    stamp = datetime.fromisoformat(run['updated_at'].replace('Z', '+00:00'))
    zip_name = f'test-results-{stamp:%Y%m%d%H%M%S}.zip'
    conclusion = run.get('conclusion') or 'unknown'
    report_failed = state != 'ready' or counts['failed'] > 0
    good = conclusion == 'success' and not report_failed
    color = '#166534' if good else '#991b1b'
    jobs = ''.join(
        f'<li><a href="{html.escape(j["html_url"], quote=True)}">'
        f'{html.escape(j["name"])}</a>: {html.escape(j.get("conclusion") or "unknown")}</li>'
        for j in run.get('jobs', []))
    totals = ('No complete test results available' if counts is None else
              f'{counts["passed"]} passed, {counts["failed"]} failed/errors, '
              f'{counts["skipped"]} skipped ({counts["total"]} cases)')
    evidence_link = ''
    if 'id="evidence"' in document:
        evidence_link = ' | <a href="#evidence">Evidence images</a>'
    elif 'id="additional-evidence"' in document:
        evidence_link = ' | <a href="#additional-evidence">Evidence images</a>'
    replay_link = ''
    if 'id="gps-replay"' in document:
        replay_link = (' | <a download href="gps-replay.html">Download GPS replay</a>'
                       ' | <a href="#gps-replay">GPS map replay</a>')
    download_link = (f'<a download href="{quote(zip_name)}" style="font-weight:bold">'
                     'Download ZIP</a>')
    job_rows = ''.join(
        f'<tr><td>{job}</td><td>{values["passed"]}</td><td>{values["failed"]}</td>'
        f'<td>{values["skipped"]}</td><td>{values["total"]}</td></tr>'
        for job, values in job_reports.items())
    source_links = ''.join(
        f'<li><a href="{quote(path.name)}">{html.escape(path.name)}</a></li>'
        for path in files if path.suffix in ('.xml', '.log', '.json'))
    header = f'''<section id="build-publication" style="font:16px/1.5 sans-serif;
      padding:1.5rem;margin:1rem;border:2px solid {color};border-radius:8px">
      <h1 style="color:{color}">GitHub build: {html.escape(conclusion.upper())}</h1>
      <p><strong>Report: {state.upper()}</strong> — {totals}</p>
      <table border="1" cellpadding="6"><tr><th>CI job</th><th>Passed</th>
      <th>Failed / errors</th><th>Skipped</th><th>Total</th></tr>{job_rows}</table>
      <p>Counts represent individual JUnit cases. CTest aggregate summaries are not
      counted twice. Tests repeated in different CI jobs remain separate executions.</p>
      <p>Branch: <code>{html.escape(run['head_branch'])}</code><br>
      Commit: <code>{html.escape(run['head_sha'])}</code><br>
      Build {run['run_number']}, attempt {run.get('run_attempt', 1)}<br>
      Started: {html.escape(run['run_started_at'])}; completed: {html.escape(run['updated_at'])}</p>
      <p>{download_link}
      | <a href="{html.escape(run['html_url'], quote=True)}">Source build and artifacts</a>
      {evidence_link}{replay_link}</p><ul>{jobs}</ul>
      <details><summary>JUnit files and plain-text logs</summary><ul>{source_links}</ul></details>
      </section>'''
    body = re.search(r'<body\b[^>]*>', document, re.IGNORECASE)
    document = document[:body.end()] + header + document[body.end():]
    (output / 'report.html').write_text(document, encoding='utf-8')
    (output / 'index.html').write_text(
        '<!doctype html><html lang="en"><head><meta charset="utf-8">'
        '<meta http-equiv="refresh" content="0;url=report.html">'
        '<title>Karaburan test report</title></head><body>'
        '<a href="report.html">Open the test report</a></body></html>', encoding='utf-8')
    publication = {'run': run, 'report_state': state, 'tests': counts,
                   'job_reports': job_reports, 'zip_name': zip_name}
    (output / 'publication.json').write_text(json.dumps(publication, indent=2), encoding='utf-8')
    # ZIP entries are flat and include the report and every original evidence file.
    with ZipFile(output / zip_name, 'w', compression=ZIP_DEFLATED) as archive:
        for path in files:
            if path.name != 'report.html':
                archive.write(path, path.name)
        offline = document.replace(download_link,
                                   '<strong>Downloaded report archive</strong>', 1)
        archive.writestr('report.html', offline)
        archive.write(output / 'publication.json', 'publication.json')
    publication['files'] = {p.name: sha256(p.read_bytes())
                            for p in sorted(output.iterdir()) if p.is_file()}
    publication['embedded_images'] = len(re.findall(r'src="data:image/', document))
    (output / 'build.json').write_text(json.dumps(publication, indent=2), encoding='utf-8')
    return publication


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--report-dir', type=Path, required=True)
    parser.add_argument('--jazzy-report-dir', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--run-metadata', type=Path, required=True)
    args = parser.parse_args()
    metadata = json.loads(args.run_metadata.read_text(encoding='utf-8'))
    result = prepare(args.report_dir, args.output, metadata, args.jazzy_report_dir)
    print(f'Publication prepared: {result["report_state"]}; download {result["zip_name"]}')


if __name__ == '__main__':
    main()
