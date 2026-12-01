#!/bin/sh
# Inline src/physics.js into src/app.html.
#   shuttle-lab.html  page body for the Claude artifact (the host adds the document skeleton)
#   index.html        standalone page for GitHub Pages / opening locally
cd "$(dirname "$0")"
python3 -c "
s = open('src/app.html').read(); p = open('src/physics.js').read()
page = s.replace('/*PHYSICS*/', p)
open('shuttle-lab.html', 'w').write(page)
head = '<!doctype html>\n<html lang=\"en\">\n<meta name=\"viewport\" content=\"width=device-width, initial-scale=1, viewport-fit=cover\">\n<style>body{margin:0}</style>\n'
open('index.html', 'w').write(head + page + '\n</html>\n')
"
