#!/usr/bin/env python3
"""Adds OurVIO/LocalMapSearch.swift to the app's two targets (beside KeyframeFeatures.swift) and
PhoneVIOTests/LocalMapSearchTests.swift to the test target (beside KeyframeFeaturesTests.swift).
Keeps a copy of the project file as project.pbxproj.bak. Run from the repository's root; does
nothing if the files are in already."""
import hashlib, re, shutil, sys

P = 'PhoneVIO.xcodeproj/project.pbxproj'
s = open(P).read()
if 'LocalMapSearch.swift' in s:
    print('already in'); sys.exit(0)
shutil.copyfile(P, P + '.bak')

def ident(name):
    return hashlib.sha1(name.encode()).hexdigest()[:24].upper()

def add(s, new, like, group_line_pattern):
    """`new`: file name; `like`: a file already in the same group and build phases."""
    ref = re.search(r'\t\t([0-9A-F]{24}) /\* %s \*/ = \{isa = PBXFileReference;[^\n]*\n' % re.escape(like), s)
    builds = re.findall(r'\t\t([0-9A-F]{24}) /\* %s in Sources \*/ = \{isa = PBXBuildFile; fileRef = %s[^\n]*\n' % (re.escape(like), ref.group(1)), s)
    assert ref and builds, like
    new_ref = ident('ref ' + new)
    line = ref.group(0).replace(ref.group(1), new_ref).replace(like, new)
    s = s.replace(ref.group(0), ref.group(0) + line)
    for k, b in enumerate(builds):
        nb = ident('build %d %s' % (k, new))
        bline = re.search(r'\t\t%s /\* %s in Sources \*/ = [^\n]*\n' % (b, re.escape(like)), s).group(0)
        s = s.replace(bline, bline + bline.replace(b, nb).replace(ref.group(1), new_ref).replace(like, new))
        entry = '\t\t\t\t%s /* %s in Sources */,\n' % (b, like)
        assert s.count(entry) == 1, entry
        s = s.replace(entry, entry + '\t\t\t\t%s /* %s in Sources */,\n' % (nb, new))
    child = '\t\t\t\t%s /* %s */,\n' % (ref.group(1), like)
    assert s.count(child) == 1, child
    s = s.replace(child, child + '\t\t\t\t%s /* %s */,\n' % (new_ref, new))
    print('%s: file %s, %d build files' % (new, new_ref, len(builds)))
    return s

s = add(s, 'LocalMapSearch.swift', 'KeyframeFeatures.swift', None)
s = add(s, 'LocalMapSearchTests.swift', 'KeyframeFeaturesTests.swift', None)
open(P, 'w').write(s)
