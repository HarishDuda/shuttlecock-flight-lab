#!/bin/sh
# Inline src/physics.js into src/app.html -> shuttle-lab.html
cd "$(dirname "$0")"
python3 -c "
s=open('src/app.html').read(); p=open('src/physics.js').read()
open('shuttle-lab.html','w').write(s.replace('/*PHYSICS*/', p))
"
