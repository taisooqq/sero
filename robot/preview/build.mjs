// src.html의 importmap(CDN 주소)을 three.js 내장 data: URL로 바꿔
// 인터넷 없이 더블클릭으로 열리는 단일 파일 index.html을 만든다.
import { readFileSync, writeFileSync } from 'node:fs';

const mod = p => 'data:text/javascript;base64,' + Buffer.from(readFileSync(p)).toString('base64');
const map = {
  imports: {
    'three': mod('node_modules/three/build/three.module.js'),
    'three/addons/controls/OrbitControls.js': mod('node_modules/three/examples/jsm/controls/OrbitControls.js'),
    'three/addons/renderers/CSS2DRenderer.js': mod('node_modules/three/examples/jsm/renderers/CSS2DRenderer.js'),
  },
};
const src = readFileSync('src.html', 'utf8');
const re = /<script type="importmap">[\s\S]*?<\/script>/;
if (!re.test(src)) throw new Error('importmap not found in src.html');
const out = src.replace(re, `<script type="importmap">${JSON.stringify(map)}</script>`)
  .replace('<html lang="ko">', '<html lang="ko">\n<!-- 자동 생성 파일: 수정은 src.html에서 하고 `npm run build` -->');
writeFileSync('index.html', out);
console.log(`index.html ${(out.length / 1024 / 1024).toFixed(2)} MB`);
