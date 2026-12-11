"""Keep package failures visible and avoid counting CTest summaries twice."""

from pathlib import Path
import tempfile
import unittest
import xml.etree.ElementTree as ET

from collect_jazzy_report import collect


class CollectionTests(unittest.TestCase):

    def setUp(self):
        self.scratch = tempfile.TemporaryDirectory()
        self.addCleanup(self.scratch.cleanup)
        self.root = Path(self.scratch.name)
        self.workspace = self.root / 'ws'
        self.output = self.root / 'artifact'

    def write(self, name, content):
        path = self.workspace / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(content)

    def test_pytest_and_cmake_results_preserve_failures_without_ctest_duplicates(self):
        self.write('build/navigation/pytest.xml',
                   '<testsuite><testcase name="cleanup"><failure>still running</failure>'
                   '</testcase></testsuite>')
        self.write('build/messages/test_results/messages/lint.xunit.xml',
                   '<testsuite><testcase name="lint"/></testsuite>')
        self.write('build/messages/Testing/20261211/Test.xml',
                   '<Site><Testing><Test>duplicate aggregate</Test></Testing></Site>')
        self.write('log/latest_test/navigation/stdout_stderr.log', '\x1b[31mfailed\x1b[0m\n')
        self.assertEqual(collect(self.workspace, self.output), [])
        cases = ET.parse(self.output / 'jazzy.junit.xml').findall('.//testcase')
        self.assertEqual(len(cases), 2)
        self.assertEqual(sum(c.find('failure') is not None for c in cases), 1)
        self.assertIn('still running', (self.output / 'jazzy.junit.xml').read_text())
        self.assertEqual((self.output / 'jazzy-navigation-stdout_stderr.log').read_text(), 'failed\n')
        self.assertTrue(all(p.is_file() for p in self.output.iterdir()))

    def test_missing_results_produce_a_red_case(self):
        self.assertTrue(collect(self.workspace, self.output))
        self.assertIsNotNone(ET.parse(self.output / 'jazzy.junit.xml').find('.//failure'))

    def test_corrupt_results_are_retained_with_a_red_case(self):
        self.write('build/navigation/pytest.xml', '<broken>')
        self.assertTrue(collect(self.workspace, self.output))
        self.assertEqual((self.output / 'jazzy-navigation-0-pytest.xml').read_text(), '<broken>')
        self.assertIsNotNone(ET.parse(self.output / 'jazzy.junit.xml').find('.//failure'))


if __name__ == '__main__':
    unittest.main()
