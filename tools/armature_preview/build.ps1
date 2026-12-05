# SPDX-License-Identifier: GPL-2.0-or-later
# Build the experimental distribution from the existing x64 Release build.
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path (Join-Path $PSScriptRoot '../..')).Path
$build = Join-Path $root 'build'
$installed = Join-Path $build 'bin/Release'
$package = Join-Path $build 'armature-preview'
$intermediate = Join-Path $package 'obj'
$resources = @(Get-ChildItem -LiteralPath $installed -Directory | Where-Object Name -Match '^\d+\.\d+$')
if ($resources.Count -ne 1) { throw 'Expected one installed Blender version in build/bin/Release.' }
$cache = Get-Content -LiteralPath (Join-Path $build 'CMakeCache.txt')
$vs = ($cache -match '^CMAKE_GENERATOR_INSTANCE:INTERNAL=') -replace '^.*?=', ''
$msbuild = Join-Path $vs[0] 'MSBuild/Current/Bin/MSBuild.exe'
$exeName = 'BlendPhys-ArmaturePreview'
New-Item -ItemType Directory -Force -Path $intermediate, (Join-Path $package 'portable/config') | Out-Null

# Use the existing project's Release headers and libraries. All writable compiler/linker
# outputs go into the preview tree; skip CMake regeneration and dependency builds.
$overrides = Join-Path $intermediate 'preview.targets'
@'
<Project xmlns="http://schemas.microsoft.com/developer/msbuild/2003">
  <ItemGroup>
    <CustomBuild Remove="@(CustomBuild)" />
    <ProjectReference Remove="@(ProjectReference)" />
    <ClCompile Remove="@(ClCompile)" />
    <ResourceCompile Remove="@(ResourceCompile)" />
    <Object Include="$(MSBuildProjectDirectory)/blender.dir/Release/creator.obj;$(MSBuildProjectDirectory)/blender.dir/Release/creator_args.obj;$(MSBuildProjectDirectory)/blender.dir/Release/creator_signals.obj;$(MSBuildProjectDirectory)/blender.dir/Release/buildinfo.obj;$(MSBuildProjectDirectory)/blender.dir/Release/winblender.res" />
  </ItemGroup>
  <ItemDefinitionGroup>
    <Link>
      <GenerateDebugInformation>false</GenerateDebugInformation>
      <ImportLibrary>$(IntDir)preview.lib</ImportLibrary>
      <ProgramDataBaseFile>$(IntDir)preview.pdb</ProgramDataBaseFile>
      <StripPrivateSymbols></StripPrivateSymbols>
    </Link>
  </ItemDefinitionGroup>
</Project>
'@ | Set-Content -LiteralPath $overrides -Encoding utf8
$project = Join-Path $build 'source/creator/blender.vcxproj'
& $msbuild $project '-t:Build' '-p:Configuration=Release' '-p:Platform=x64' '-p:BuildProjectReferences=false' `
    "-p:TargetName=$exeName" "-p:OutDir=$package/" "-p:IntDir=$intermediate/" `
    "-p:ForceImportBeforeCppTargets=$overrides" '-nologo' '-v:minimal'
if ($LASTEXITCODE) { throw "Preview link failed ($LASTEXITCODE)." }

# Copy the installed resources; the preview's startup module lives only in this distribution.
foreach ($dir in @($resources[0].Name, 'blender.crt', 'blender.shared', 'license')) {
    & robocopy (Join-Path $installed $dir) (Join-Path $package $dir) /E /XJ /R:1 /W:1 /NFL /NDL /NJH /NJS /NP
    if ($LASTEXITCODE -ge 8) { throw "Copy of $dir failed ($LASTEXITCODE)." }
}
& robocopy $installed $package '*.dll' '*.json' /R:1 /W:1 /NFL /NDL /NJH /NJS /NP
if ($LASTEXITCODE -ge 8) { throw "Copy of runtime libraries failed ($LASTEXITCODE)." }
$startup = Join-Path $package "$($resources[0].Name)/scripts/startup"
Copy-Item -LiteralPath (Join-Path $root 'scripts/startup/armature_preview.py') -Destination $startup
Copy-Item -LiteralPath (Join-Path $root 'scripts/modules/armature_ground.py') -Destination (Join-Path $package "$($resources[0].Name)/scripts/modules")
Copy-Item -LiteralPath (Join-Path $root 'scripts/modules/armature_balance.py') -Destination (Join-Path $package "$($resources[0].Name)/scripts/modules")
foreach ($menu in @('space_dopesheet.py', 'space_graph.py')) {
    Copy-Item -LiteralPath (Join-Path $root "scripts/startup/bl_ui/$menu") -Destination (Join-Path $startup 'bl_ui')
}
$exe = Join-Path $package "$exeName.exe"
& $exe --background --factory-startup --python-exit-code 1 --python (Join-Path $PSScriptRoot 'demo.py') -- $package
if ($LASTEXITCODE) { throw "Demo generation failed ($LASTEXITCODE)." }
& $exe --background --factory-startup --python-exit-code 1 --python (Join-Path $root 'tests/python/bl_armature_physics_preview.py')
if ($LASTEXITCODE) { throw "Preview regression test failed ($LASTEXITCODE)." }
Write-Output $exe
