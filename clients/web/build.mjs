import { createHash } from 'node:crypto';
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { gzipSync } from 'node:zlib';
import { build } from 'esbuild';

const hash = path => createHash('sha256').update(readFileSync(path)).digest('hex');
const inputs = [
    '.node-version', 'build.mjs', 'package-lock.json', 'package.json', 'tsconfig.json',
    ...readdirSync('src').map(file => 'src/' + file),
].sort();
const fingerprint = () => JSON.stringify(
    Object.fromEntries(inputs.map(path => [path, hash(path)])), null, 2) + '\n';

async function bundle(entry) {
    const result = await build({
        entryPoints: [entry], bundle: true, minify: true,
        write: false, target: 'es2020', charset: 'utf8',
    });
    if (result.outputFiles.length !== 1) throw Error('Unexpected external resource');
    return result.outputFiles[0].text;
}

const source = fingerprint();
const css = await bundle('src/theme.css');
const script = await bundle('src/app.ts');
const html = readFileSync('src/index.html', 'utf8')
    .replace('/*CSS*/', () => css)
    .replace('/*APP*/', () => script);
const gzip = gzipSync(html, { level: 9 });
// RFC 1952 OS field. The same HTML is deployed from Windows and Linux.
gzip[9] = 255;
if (source !== fingerprint()) throw Error('Source changed during build');
mkdirSync('dist', { recursive: true });
writeFileSync('dist/index.html', html);
writeFileSync('dist/index.html.gz', gzip);
writeFileSync('dist/source-digest.json', source);
const sums = ['index.html', 'index.html.gz', 'source-digest.json']
    .map(name => hash('dist/' + name) + '  ' + name + '\n').join('');
writeFileSync('dist/SHA256SUMS', sums);
console.log('FishBot Mobile', Buffer.byteLength(html), 'B | gzip', gzip.length, 'B');
console.log(sums.trim());
