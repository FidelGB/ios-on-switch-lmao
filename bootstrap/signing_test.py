import plistlib
import subprocess
import tempfile
import unittest
from pathlib import Path

from bootstrap.signing import describe_bundle_symlinks, sign_bundle


class SigningTests(unittest.TestCase):
    def test_describe_bundle_symlinks_reports_resolution_and_containment(self):
        with tempfile.TemporaryDirectory() as temporary:
            work = Path(temporary)
            bundle = work / 'Sileo.app'
            resources = bundle / 'Resources'
            resources.mkdir(parents=True)
            (resources / 'inside.txt').write_text('inside')
            outside = work / 'outside.txt'
            outside.write_text('outside')
            (bundle / 'inside-link').symlink_to('Resources/inside.txt')
            (bundle / 'outside-link').symlink_to(outside)
            (bundle / 'dangling-link').symlink_to('missing.txt')

            report = describe_bundle_symlinks(bundle)

            self.assertIn('inside-link -> Resources/inside.txt', report)
            self.assertIn('exists=True | within_bundle=True | type=file', report)
            self.assertIn('outside-link -> ', report)
            self.assertIn('exists=True | within_bundle=False | type=file', report)
            self.assertIn('dangling-link -> missing.txt', report)
            self.assertIn('exists=False | within_bundle=True | type=other', report)


    def test_bundle_seals_resources_info_and_nested_code(self):
        with tempfile.TemporaryDirectory() as temporary:
            work = Path(temporary)
            source = work / 'source.app'
            nested = source / 'PlugIns' / 'nested.appex'
            nested.mkdir(parents=True)
            fixture = work / 'main'
            subprocess.run(
                ['/usr/bin/xcrun', '--sdk', 'macosx', 'clang', '-arch', 'arm64', '-x', 'c', '-', '-o', str(fixture)],
                input=b'int main(void) { return 0; }\n',
                capture_output=True,
                check=True,
            )
            for bundle, identifier in (
                (source, 'com.brunostjohn.switch.fixture'),
                (nested, 'com.brunostjohn.switch.plugin'),
            ):
                info_data = plistlib.dumps(
                    {
                        'CFBundleIdentifier': identifier,
                        'CFBundleExecutable': 'main',
                        'CFBundlePackageType': 'APPL' if bundle == source else 'XPC!',
                    }
                )
                if bundle == source:
                    info_target = work / 'root-Info.plist'
                    info_target.write_bytes(info_data)
                    (bundle / 'Info.plist').symlink_to(info_target)
                    (bundle / 'main').symlink_to(fixture)
                else:
                    (bundle / 'Info.plist').write_bytes(info_data)
                    (bundle / 'main').write_bytes(fixture.read_bytes())
                    (bundle / 'main').chmod(0o755)
            (source / 'resource.txt').write_text('sealed resource')
            external_resource = work / 'external-resource.txt'
            external_resource.write_text('linked resource')
            (source / 'linked-resource.txt').symlink_to(external_resource)
            entitlements = work / 'entitlements.plist'
            entitlements.write_bytes(plistlib.dumps({'com.apple.private.security.no-container': True}))
            signed = sign_bundle(source, work / 'signed.app', entitlements)
            self.assertTrue((signed / '_CodeSignature/CodeResources').is_file())
            self.assertTrue((signed / 'PlugIns/nested.appex/_CodeSignature/CodeResources').is_file())
            self.assertFalse((signed / 'Info.plist').is_symlink())
            self.assertFalse((signed / 'main').is_symlink())
            self.assertFalse((signed / 'linked-resource.txt').is_symlink())
            self.assertEqual((signed / 'linked-resource.txt').read_text(), 'linked resource')
            for relative in ('Info.plist', 'resource.txt', 'linked-resource.txt', 'PlugIns/nested.appex/main'):
                with self.subTest(relative=relative):
                    target = signed / relative
                    original = target.read_bytes()
                    target.write_bytes(original + b'changed')
                    result = subprocess.run(
                        ['/usr/bin/codesign', '--verify', '--deep', '--strict', str(signed)],
                        capture_output=True,
                        check=False,
                    )
                    self.assertNotEqual(result.returncode, 0)
                    target.write_bytes(original)


if __name__ == '__main__':
    unittest.main()
