// The wheel bundles the web app. Keep the fonts' and runtime packages' license text with it.
import { readFile, writeFile } from 'node:fs/promises';

const lock = JSON.parse(await readFile('package-lock.json', 'utf8'));
const notices = [];
for (const [path, pkg] of Object.entries(lock.packages)) {
  if (!path || pkg.dev) continue;
  const license = await readFile(`${path}/LICENSE`, 'utf8');
  notices.push(`${path.slice('node_modules/'.length)} ${pkg.version}\n\n${license.trim()}`);
}
await writeFile('dist/THIRD-PARTY-NOTICES.txt', notices.join('\n\n-----\n\n') + '\n');
