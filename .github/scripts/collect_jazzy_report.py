"""Collect canonical colcon JUnit results and readable logs into a flat artifact."""

import argparse
from copy import deepcopy
import json
from pathlib import Path
import re
import xml.etree.ElementTree as ET


ANSI = re.compile(r'\x1b\[[0-?]*[ -/]*[@-~]')


def failure(suite, name, message):
    case = ET.SubElement(suite, 'testcase', classname='artifacts', name=name)
    ET.SubElement(case, 'failure', message=message).text = message


def collect(workspace, output):
    output.mkdir(parents=True, exist_ok=True)
    suite = ET.Element('testsuite', name='jazzy_build')
    inputs = []
    errors = []
    build = workspace / 'build'
    for package in sorted(build.iterdir()) if build.is_dir() else []:
        if not package.is_dir():
            continue
        # CTest's Testing/*/Test.xml is an aggregate, not another execution.
        paths = [package / 'pytest.xml', *sorted((package / 'test_results').rglob('*.xml'))]
        for index, source in enumerate(p for p in paths if p.is_file()):
            name = f'jazzy-{package.name}-{index}-{source.name}'
            data = source.read_bytes()
            (output / name).write_bytes(data)
            inputs.append(name)
            try:
                root = ET.fromstring(data)
                if root.tag not in ('testsuite', 'testsuites'):
                    raise ValueError(f'Unsupported JUnit root {root.tag}')
                for original in root.iter('testcase'):
                    case = deepcopy(original)
                    case.set('classname', f'{package.name}.{case.get("classname", "tests")}')
                    suite.append(case)
            except (ET.ParseError, ValueError) as error:
                message = f'Cannot read {name}: {error}'
                errors.append(message)
                failure(suite, name, message)
    if not list(suite):
        message = 'jazzy_build did not produce any canonical JUnit test cases'
        errors.append(message)
        failure(suite, 'junit_results_created', message)
    logs = workspace / 'log' / 'latest_test'
    for package in sorted(logs.iterdir()) if logs.is_dir() else []:
        if not package.is_dir():
            continue
        for source in sorted(package.glob('*.log')):
            text = ANSI.sub('', source.read_text(errors='replace'))
            (output / f'jazzy-{package.name}-{source.name}').write_text(text, encoding='utf-8')
    cases = list(suite)
    counts = {'total': len(cases),
              'failed': sum(c.find('failure') is not None or c.find('error') is not None for c in cases),
              'skipped': sum(c.find('skipped') is not None for c in cases)}
    suite.set('tests', str(counts['total']))
    ET.ElementTree(suite).write(output / 'jazzy.junit.xml', encoding='utf-8', xml_declaration=True)
    (output / 'jazzy-results.json').write_text(json.dumps({
        'job': 'jazzy_build', 'tests': counts, 'inputs': inputs, 'collection_errors': errors,
    }, indent=2), encoding='utf-8')
    return errors


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--workspace', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    errors = collect(args.workspace, args.output)
    for error in errors:
        print(error)
    return int(bool(errors))


if __name__ == '__main__':
    raise SystemExit(main())
