import re
from pathlib import Path

p = Path(r'E:\Robot\Robot\RobotTpStrategy\RobotTpStrategy.vcxproj')
t = p.read_text(encoding='utf-8')
strats = sorted(Path(r'E:\Robot\Robot\RobotTpStrategy\src\planning\strategies').glob('*.cpp'))

headers = [
    r'inc\planning\RobotTpStrategyCoordinates.h',
    r'inc\planning\RobotTpStrategyParamSchema.h',
    r'inc\planning\RobotTpStrategyProcessCatalog.h',
    r'inc\planning\RobotTpStrategyRuntime.h',
    r'inc\planning\RobotTpStrategyTypes.h',
    r'inc\planning\RobotTpStrategyFactory.h',
    r'inc\planning\RobotTpStrategyRegistry.h',
    r'inc\planning\RobotTpStrategyManager.h',
    r'inc\planning\RobotTpStrategyHelpers.h',
    r'inc\planning\RobotTpStrategyPipeline.h',
]
sources = [
    r'..\RobotBackend\src\RobotDllMain.cpp',
    r'src\planning\RobotTpStrategyCoordinates.cpp',
    r'src\planning\RobotTpStrategyParamSchema.cpp',
    r'src\planning\RobotTpStrategyProcessCatalog.cpp',
    r'src\planning\RobotTpStrategyRuntime.cpp',
    r'src\planning\RobotTpStrategyTypes.cpp',
    r'src\planning\RobotTpStrategyRegistry.cpp',
    r'src\planning\RobotTpStrategyManager.cpp',
    r'src\planning\RobotTpStrategyHelpers.cpp',
    r'src\planning\RobotTpStrategyFactory.cpp',
    r'src\planning\RobotTpStrategyPipeline.cpp',
] + [rf'src\planning\strategies\{x.name}' for x in strats]

def replace_include_group(_):
    lines = ['  <ItemGroup>']
    for h in headers:
        lines.append(f'    <ClInclude Include="{h}" />')
    lines.append('  </ItemGroup>')
    return '\n'.join(lines)

def replace_compile_group(_):
    lines = ['  <ItemGroup>']
    for s in sources:
        lines.append(f'    <ClCompile Include="{s}" />')
    lines.append('  </ItemGroup>')
    return '\n'.join(lines)

t = re.sub(
    r'<ItemGroup>\s*<ClInclude Include="inc\\planning[\s\S]*?</ItemGroup>',
    replace_include_group,
    t,
    count=1,
)
t = re.sub(
    r'<ItemGroup>\s*<ClCompile Include="\.\.\\RobotBackend[\s\S]*?</ItemGroup>',
    replace_compile_group,
    t,
    count=1,
)
p.write_text(t, encoding='utf-8')
print('sources', len(sources))
