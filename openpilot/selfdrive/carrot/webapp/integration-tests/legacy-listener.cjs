#!/usr/bin/env node
// Only used inside boot.sh's network namespace, with the legacy HTML fixture.
const { readFileSync, readlinkSync } = require('node:fs');
if (!process.env.CARROT_WEB_ORIGINAL_NETNS ||
    readlinkSync('/proc/self/ns/net') === process.env.CARROT_WEB_ORIGINAL_NETNS) process.exit(1);
const entry = readFileSync(__dirname + '/index.html');
require('node:http').createServer((_req, res) => res.end(entry)).listen(7000, '192.0.2.10');
