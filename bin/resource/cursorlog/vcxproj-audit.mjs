import fs from 'fs';
import path from 'path';

const root = 'E:/Robot/Robot';

function extractEntries(xml, tags) {
  const entries = [];
  for (const tag of tags) {
    const re = new RegExp(`<${tag}\\s+Include="([^"]+)"`, 'g');
    let m;
    while ((m = re.exec(xml))) {
      entries.push({ type: tag, include: m[1].replace(/\//g, '\\') });
    }
  }
  return entries;
}

function extractFilterMap(xml, tags) {
  const map = new Map();
  for (const tag of tags) {
    const re = new RegExp(`<${tag}\\s+Include="([^"]+)"(?:\\s*/>|[^]*?</${tag}>)`, 'g');
    let m;
    while ((m = re.exec(xml))) {
      const inc = m[1].replace(/\//g, '\\');
      const block = m[0];
      const fm = block.match(/<Filter>([^<]*)<\/Filter>/);
      map.set(`${tag}|${inc}`, fm ? fm[1] : null);
    }
  }
  return map;
}

function recommendFilter(inc) {
  const parts = inc.split('\\');
  for (let i = 0; i < parts.length; i++) {
    if ((parts[i] === 'inc' || parts[i] === 'src') && i + 1 < parts.length) {
      const kind = parts[i] === 'inc' ? 'Header Files' : 'Source Files';
      let domain = parts[i + 1];
      if (i + 2 < parts.length && !parts[i + 2].includes('.')) {
        return `${kind}\\${domain}\\${parts[i + 2]}`;
      }
      return `${kind}\\${domain}`;
    }
  }
  return /\.(h|hpp|inl)$/i.test(inc) ? 'Header Files' : 'Source Files';
}

function auditProject(vcxPath) {
  const dir = path.dirname(vcxPath);
  const name = path.basename(vcxPath, '.vcxproj');
  const filtPath = path.join(dir, `${name}.vcxproj.filters`);
  const tags = ['ClCompile', 'ClInclude', 'QtMoc'];
  const vcxXml = fs.readFileSync(vcxPath, 'utf8');
  const entries = extractEntries(vcxXml, tags);
  const result = {
    project: vcxPath.replace(/\\/g, '/'),
    filtersExists: fs.existsSync(filtPath),
    totalEntries: entries.length,
    missingFromFilters: [],
    noFilterTag: [],
    misplaced: [],
    orphanInFilters: [],
    filterConventions: [],
  };

  if (!result.filtersExists) {
    for (const e of entries) {
      result.missingFromFilters.push({ ...e, recommendedFilter: recommendFilter(e.include) });
    }
    return result;
  }

  const filtXml = fs.readFileSync(filtPath, 'utf8');
  const filtMap = extractFilterMap(filtXml, tags);
  const conventions = new Set();

  for (const e of entries) {
    const key = `${e.type}|${e.include}`;
    const rec = recommendFilter(e.include);
    if (!filtMap.has(key)) {
      result.missingFromFilters.push({ ...e, recommendedFilter: rec });
    } else {
      const f = filtMap.get(key);
      if (!f) {
        result.noFilterTag.push({ ...e, recommendedFilter: rec });
      } else {
        conventions.add(f);
        if (f !== rec && !e.include.includes('RobotDllMain')) {
          result.misplaced.push({ ...e, currentFilter: f, recommendedFilter: rec });
        }
      }
    }
  }

  const vcxKeys = new Set(entries.map(e => `${e.type}|${e.include}`));
  for (const [key, f] of filtMap) {
    if (!vcxKeys.has(key)) {
      const [type, include] = key.split('|');
      result.orphanInFilters.push({ type, include, filter: f });
    }
  }

  result.filterConventions = [...conventions].sort();
  return result;
}

const projects = [];
const missingFiltersEntirely = [];

for (const dir of fs.readdirSync(root, { withFileTypes: true })) {
  if (!dir.isDirectory()) continue;
  const vcx = path.join(root, dir.name, `${dir.name}.vcxproj`);
  if (!fs.existsSync(vcx)) continue;
  const r = auditProject(vcx);
  projects.push(r);
  if (!r.filtersExists) missingFiltersEntirely.push(r.project);
}

console.log(JSON.stringify({ missingFiltersEntirely, projects }, null, 2));
