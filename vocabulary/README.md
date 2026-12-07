# ORB vocabulary

`ORBvoc.bin` (49 MB, not in git) is the ORB vocabulary of upstream ORB-SLAM3
(`Vocabulary/ORBvoc.txt`, commit 4452a3c) in a binary layout that the port loads in 0.1-0.2 s
(`ORBVocabulary.loadFromBinaryFile`, StrayScanner/OrbSlamSwift/ORBVocabulary.swift). The Xcode
project copies it into the app; without it the build fails ("Build input file cannot be found").

Make it once after cloning:

```bash
scripts/make_vocabulary/build.sh                      # downloads upstream's ORBvoc.txt.tar.gz
scripts/make_vocabulary/build.sh <ORBvoc.txt.tar.gz>  # or from a copy you have
```

The converter reads the text with the port's own text loader and checks that the written file
loads back as the same vocabulary (1,082,074 nodes, 971,815 words). Its output is byte-identical
to the `ORBvoc.bin` the C++ build of ORB-SLAM3 writes from the same text.
