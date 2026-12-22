#!/usr/bin/env python3
"""Adds PhoneVIO/places.pvoc (the place vocabulary for relocalisation and joining maps,
scripts/vocab_train) to the app's two targets as a resource, beside PrivacyInfo.xcprivacy.
Keeps a copy of the project file as project.pbxproj.bak. Run from the repository's root; does
nothing if the file is in already."""
import hashlib, re, shutil, sys

P = 'PhoneVIO.xcodeproj/project.pbxproj'
s = open(P).read()
NEW, LIKE = 'places.pvoc', 'PrivacyInfo.xcprivacy'
if NEW in s:
    print('already in'); sys.exit(0)
shutil.copyfile(P, P + '.bak')

def ident(name):
    return hashlib.sha1(name.encode()).hexdigest()[:24].upper()

ref = re.search(r'\t\t([0-9A-F]{24}) /\* %s \*/ = \{isa = PBXFileReference;[^\n]*\n' % re.escape(LIKE), s)
builds = re.findall(r'\t\t([0-9A-F]{24}) /\* %s in Resources \*/ = \{isa = PBXBuildFile; fileRef = %s[^\n]*\n' % (re.escape(LIKE), ref.group(1)), s)
assert ref and len(builds) == 2
new_ref = ident('ref ' + NEW)
line = ref.group(0).replace(ref.group(1), new_ref).replace(LIKE, NEW).replace('lastKnownFileType = text.xml', 'lastKnownFileType = file')
s = s.replace(ref.group(0), ref.group(0) + line)
for k, b in enumerate(builds):
    nb = ident('build %d %s' % (k, NEW))
    bline = re.search(r'\t\t%s /\* %s in Resources \*/ = [^\n]*\n' % (b, re.escape(LIKE)), s).group(0)
    s = s.replace(bline, bline + bline.replace(b, nb).replace(ref.group(1), new_ref).replace(LIKE, NEW))
    entry = '\t\t\t\t%s /* %s in Resources */,\n' % (b, LIKE)
    assert s.count(entry) == 1, entry
    s = s.replace(entry, entry + '\t\t\t\t%s /* %s in Resources */,\n' % (nb, NEW))
child = '\t\t\t\t%s /* %s */,\n' % (ref.group(1), LIKE)
assert s.count(child) == 1, child
s = s.replace(child, child + '\t\t\t\t%s /* %s */,\n' % (new_ref, NEW))
open(P, 'w').write(s)
print('%s: file %s, %d build files' % (NEW, new_ref, len(builds)))
