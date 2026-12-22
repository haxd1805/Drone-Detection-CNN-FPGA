param(
    [string]$MdPath,
    [string]$OutDocx
)
$ErrorActionPreference = 'Stop'
Add-Type -AssemblyName System.IO.Compression
Add-Type -AssemblyName System.IO.Compression.FileSystem

function Escape-Xml([string]$s) {
    if ($null -eq $s) { return "" }
    return $s.Replace('&','&amp;').Replace('<','&lt;').Replace('>','&gt;').Replace('"','&quot;')
}

# Convert LaTeX inline/display snippets to clean Unicode math for Word
function Clean-Math([string]$s) {
    if ($null -eq $s) { return "" }
    $r = $s
    $r = $r -replace '\\times','×' -replace '\\cdot','·' -replace '\\to','→' -replace '\\rightarrow','→'
    $r = $r -replace '\\Rightarrow','⇒' -replace '\\implies','⇒' -replace '\\ge','≥' -replace '\\le','≤'
    $r = $r -replace '\\approx','≈' -replace '\\sim','~' -replace '\\pm','±' -replace '\\circ','°'
    $r = $r -replace '\\land','∧' -replace '\\neg','¬' -replace '\\Theta_\{JA\}','Θ_JA'
    $r = $r -replace '\\eta_\{overall\}','η_overall' -replace '\\eta_\{lane\}','η_lane' -replace '\\eta_\{schedule\}','η_schedule'
    $r = $r -replace '\\lceil\s*','⌈' -replace '\s*\\rceil','⌉'
    $r = $r -replace '\\mathbf\{([^}]*)\}','**$1**'
    $r = $r -replace '\\text\{([^}]*)\}','$1'
    $r = $r -replace '\\d?frac\{([^}]*)\}\{([^}]*)\}','($1) / ($2)'
    $r = $r -replace '_\{([^}]*)\}','_$1'
    $r = $r -replace '\^\{([^}]*)\}','^$1'
    $r = $r -replace '\[([^\]]+)\]\(file:///[^)]+\)','$1'
    $r = $r -replace '\$\$','' -replace '\$',''
    $r = $r -replace '\\,','' -replace '\\dots','...'
    return $r
}

# Parse inline markdown (**bold**, *italic*, `code`) into Word <w:r> runs
function Format-Runs([string]$text, [string]$baseRPr = "") {
    $t = Clean-Math $text
    $sb = New-Object System.Text.StringBuilder
    $pattern = '(\*\*[^*]+\*\*|`[^`]+`|\*[^*]+\*)'
    $parts = [regex]::Split($t, $pattern)
    foreach ($p in $parts) {
        if ([string]::IsNullOrEmpty($p)) { continue }
        if ($p.StartsWith('**') -and $p.EndsWith('**') -and $p.Length -ge 4) {
            $val = Escape-Xml ($p.Substring(2, $p.Length - 4))
            [void]$sb.Append("<w:r><w:rPr>$baseRPr<w:b/><w:bCs/></w:rPr><w:t xml:space=`"preserve`">$val</w:t></w:r>")
        } elseif ($p.StartsWith('`') -and $p.EndsWith('`') -and $p.Length -ge 2) {
            $val = Escape-Xml ($p.Substring(1, $p.Length - 2))
            [void]$sb.Append("<w:r><w:rPr>$baseRPr<w:rFonts w:ascii=`"Consolas`" w:hAnsi=`"Consolas`"/><w:sz w:val=`"21`"/><w:shd w:val=`"clear`" w:color=`"auto`" w:fill=`"EDEDED`"/></w:rPr><w:t xml:space=`"preserve`">$val</w:t></w:r>")
        } elseif ($p.StartsWith('*') -and $p.EndsWith('*') -and $p.Length -ge 2) {
            $val = Escape-Xml ($p.Substring(1, $p.Length - 2))
            [void]$sb.Append("<w:r><w:rPr>$baseRPr<w:i/><w:iCs/></w:rPr><w:t xml:space=`"preserve`">$val</w:t></w:r>")
        } else {
            $val = Escape-Xml $p
            [void]$sb.Append("<w:r><w:rPr>$baseRPr</w:rPr><w:t xml:space=`"preserve`">$val</w:t></w:r>")
        }
    }
    return $sb.ToString()
}

$lines = Get-Content -Path $MdPath -Encoding UTF8
$body = New-Object System.Text.StringBuilder

$inCode = $false
$inTable = $false
$tableRows = New-Object System.Collections.Generic.List[object]
$tableAlign = @()

function Flush-Table {
    if (-not $script:inTable -or $script:tableRows.Count -eq 0) { return }
    [void]$body.Append('<w:tbl><w:tblPr><w:tblW w:w="5000" w:type="pct"/><w:tblBorders>')
    foreach ($side in @('top','left','bottom','right','insideH','insideV')) {
        [void]$body.Append("<w:$side w:val=`"single`" w:sz=`"6`" w:space=`"0`" w:color=`"8EA9DB`"/>")
    }
    [void]$body.Append('</w:tblBorders><w:tblCellMar><w:top w:w="70" w:type="dxa"/><w:left w:w="100" w:type="dxa"/><w:bottom w:w="70" w:type="dxa"/><w:right w:w="100" w:type="dxa"/></w:tblCellMar></w:tblPr>')

    for ($rIdx = 0; $rIdx -lt $script:tableRows.Count; $rIdx++) {
        $cells = $script:tableRows[$rIdx]
        $isHdr = ($rIdx -eq 0)
        [void]$body.Append('<w:tr><w:trPr><w:cantSplit/>')
        if ($isHdr) { [void]$body.Append('<w:tblHeader/>') }
        [void]$body.Append('</w:trPr>')
        $fill = if ($isHdr) { '1F4E79' } elseif ($rIdx % 2 -eq 0) { 'F2F6FC' } else { 'FFFFFF' }
        $rPr  = if ($isHdr) { '<w:b/><w:bCs/><w:color w:val="FFFFFF"/><w:sz w:val="21"/><w:szCs w:val="21"/>' } else { '<w:sz w:val="21"/><w:szCs w:val="21"/>' }
        for ($cIdx = 0; $cIdx -lt $cells.Count; $cIdx++) {
            $align = if ($isHdr) { 'center' } elseif ($cIdx -lt $script:tableAlign.Count) { $script:tableAlign[$cIdx] } else { 'left' }
            $cellText = $cells[$cIdx].Trim() -replace '<br\s*/?>',' / '
            $runs = Format-Runs $cellText $rPr
            [void]$body.Append("<w:tc><w:tcPr><w:shd w:val=`"clear`" w:color=`"auto`" w:fill=`"$fill`"/><w:vAlign w:val=`"center`"/></w:tcPr><w:p><w:pPr><w:spacing w:before=`"20`" w:after=`"20`" w:line=`"240`" w:lineRule=`"auto`"/><w:jc w:val=`"$align`"/></w:pPr>$runs</w:p></w:tc>")
        }
        [void]$body.Append('</w:tr>')
    }
    [void]$body.Append('</w:tbl><w:p><w:pPr><w:spacing w:before="60" w:after="60"/></w:pPr></w:p>')
    $script:inTable = $false
    $script:tableRows.Clear()
    $script:tableAlign = @()
}

foreach ($rawLine in $lines) {
    $line = $rawLine.TrimEnd()
    if ($line -match '^```') {
        Flush-Table
        $inCode = -not $inCode
        continue
    }
    if ($inCode) { continue }

    if ($line -match '^\|(.+)\|$') {
        $parts = $Matches[1].Split('|') | ForEach-Object { $_.Trim() }
        if ($parts[0] -match '^:?-{2,}:?$') {
            $tableAlign = foreach ($col in $parts) {
                if ($col.EndsWith(':') -and $col.StartsWith(':')) { 'center' }
                elseif ($col.EndsWith(':')) { 'right' }
                else { 'left' }
            }
            continue
        }
        $inTable = $true
        $tableRows.Add($parts)
        continue
    } else {
        Flush-Table
    }

    if ([string]::IsNullOrWhiteSpace($line) -or $line -match '^---+$') { continue }

    if ($line -match '^#\s+(.+)$') {
        $runs = Format-Runs $Matches[1] '<w:b/><w:bCs/><w:color w:val="1F4E79"/><w:sz w:val="32"/><w:szCs w:val="32"/>'
        [void]$body.Append("<w:p><w:pPr><w:spacing w:before=`"240`" w:after=`"160`"/><w:jc w:val=`"center`"/></w:pPr>$runs</w:p>")
    } elseif ($line -match '^##\s+(.+)$') {
        $runs = Format-Runs $Matches[1] '<w:b/><w:bCs/><w:color w:val="1F4E79"/><w:sz w:val="28"/><w:szCs w:val="28"/>'
        [void]$body.Append("<w:p><w:pPr><w:pBdr><w:bottom w:val=`"single`" w:sz=`"6`" w:space=`"4`" w:color=`"1F4E79`"/></w:pBdr><w:spacing w:before=`"260`" w:after=`"120`"/></w:pPr>$runs</w:p>")
    } elseif ($line -match '^###\s+(.+)$') {
        $runs = Format-Runs $Matches[1] '<w:b/><w:bCs/><w:color w:val="2E75B6"/><w:sz w:val="26"/><w:szCs w:val="26"/>'
        [void]$body.Append("<w:p><w:pPr><w:spacing w:before=`"180`" w:after=`"80`"/></w:pPr>$runs</w:p>")
    } elseif ($line -match '^>\s*\[!(IMPORTANT|TIP|NOTE|WARNING)\]') {
        continue
    } elseif ($line -match '^>\s*(.+)$') {
        $runs = Format-Runs $Matches[1] '<w:sz w:val="24"/><w:szCs w:val="24"/>'
        [void]$body.Append("<w:p><w:pPr><w:pBdr><w:left w:val=`"single`" w:sz=`"18`" w:space=`"8`" w:color=`"2E75B6`"/></w:pBdr><w:shd w:val=`"clear`" w:color=`"auto`" w:fill=`"EDF4FB`"/><w:ind w:left=`"240`" w:right=`"120`"/><w:spacing w:before=`"80`" w:after=`"80`" w:line=`"280`" w:lineRule=`"auto`"/></w:pPr>$runs</w:p>")
    } elseif ($line -match '^\$\$(\s*.+\s*)\$\$$') {
        $runs = Format-Runs $Matches[1] '<w:b/><w:i/><w:sz w:val="25"/><w:szCs w:val="25"/>'
        [void]$body.Append("<w:p><w:pPr><w:spacing w:before=`"100`" w:after=`"100`"/><w:jc w:val=`"center`"/></w:pPr>$runs</w:p>")
    } elseif ($line -match '^(\s*)[-*]\s+(.+)$') {
        $indent = if ($Matches[1].Length -ge 2) { 720 } else { 360 }
        $runs = Format-Runs ("• " + $Matches[2]) '<w:sz w:val="26"/><w:szCs w:val="26"/>'
        [void]$body.Append("<w:p><w:pPr><w:ind w:left=`"$indent`" w:hanging=`"240`"/><w:spacing w:before=`"40`" w:after=`"60`" w:line=`"300`" w:lineRule=`"auto`"/><w:jc w:val=`"both`"/></w:pPr>$runs</w:p>")
    } elseif ($line -match '^(\s*)(\d+\.)\s+(.+)$') {
        $indent = if ($Matches[1].Length -ge 2) { 720 } else { 360 }
        $runs = Format-Runs ("**" + $Matches[2] + "** " + $Matches[3]) '<w:sz w:val="26"/><w:szCs w:val="26"/>'
        [void]$body.Append("<w:p><w:pPr><w:ind w:left=`"$indent`" w:hanging=`"280`"/><w:spacing w:before=`"60`" w:after=`"80`" w:line=`"300`" w:lineRule=`"auto`"/><w:jc w:val=`"both`"/></w:pPr>$runs</w:p>")
    } else {
        $runs = Format-Runs $line '<w:sz w:val="26"/><w:szCs w:val="26"/>'
        [void]$body.Append("<w:p><w:pPr><w:spacing w:before=`"60`" w:after=`"100`" w:line=`"312`" w:lineRule=`"auto`"/><w:jc w:val=`"both`"/></w:pPr>$runs</w:p>")
    }
}
Flush-Table

$contentTypes = @'
<?xml version="1.0" encoding="UTF-8" standalone="yes"?>
<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">
  <Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>
  <Default Extension="xml" ContentType="application/xml"/>
  <Override PartName="/word/document.xml" ContentType="application/vnd.openxmlformats-officedocument.wordprocessingml.document.main+xml"/>
  <Override PartName="/word/styles.xml" ContentType="application/vnd.openxmlformats-officedocument.wordprocessingml.styles+xml"/>
</Types>
'@

$rels = @'
<?xml version="1.0" encoding="UTF-8" standalone="yes"?>
<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">
  <Relationship Id="rId1" Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/officeDocument" Target="word/document.xml"/>
</Relationships>
'@

$wordRels = @'
<?xml version="1.0" encoding="UTF-8" standalone="yes"?>
<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">
  <Relationship Id="rId1" Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/styles" Target="styles.xml"/>
</Relationships>
'@

$styles = @'
<?xml version="1.0" encoding="UTF-8" standalone="yes"?>
<w:styles xmlns:w="http://schemas.openxmlformats.org/wordprocessingml/2006/main">
  <w:docDefaults>
    <w:rPrDefault>
      <w:rPr>
        <w:rFonts w:ascii="Times New Roman" w:hAnsi="Times New Roman" w:cs="Times New Roman"/>
        <w:sz w:val="26"/>
        <w:szCs w:val="26"/>
        <w:lang w:val="vi-VN"/>
      </w:rPr>
    </w:rPrDefault>
  </w:docDefaults>
</w:styles>
'@

$docXml = @"
<?xml version="1.0" encoding="UTF-8" standalone="yes"?>
<w:document xmlns:w="http://schemas.openxmlformats.org/wordprocessingml/2006/main">
  <w:body>
    $($body.ToString())
    <w:sectPr>
      <w:pgSz w:w="11906" w:h="16838"/>
      <w:pgMar w:top="1134" w:right="1134" w:bottom="1134" w:left="1418" w:header="709" w:footer="709" w:gutter="0"/>
    </w:sectPr>
  </w:body>
</w:document>
"@

if (Test-Path $OutDocx) { Remove-Item $OutDocx -Force }
$fs = New-Object System.IO.FileStream($OutDocx, [System.IO.FileMode]::Create)
$zip = New-Object System.IO.Compression.ZipArchive($fs, [System.IO.Compression.ZipArchiveMode]::Create)

function Add-ZipText($zipArchive, [string]$entryName, [string]$text) {
    $entry = $zipArchive.CreateEntry($entryName)
    $utf8NoBom = New-Object System.Text.UTF8Encoding($false)
    $writer = New-Object System.IO.StreamWriter($entry.Open(), $utf8NoBom)
    $writer.Write($text)
    $writer.Dispose()
}

Add-ZipText $zip '[Content_Types].xml' $contentTypes
Add-ZipText $zip '_rels/.rels' $rels
Add-ZipText $zip 'word/_rels/document.xml.rels' $wordRels
Add-ZipText $zip 'word/styles.xml' $styles
Add-ZipText $zip 'word/document.xml' $docXml

$zip.Dispose()
$fs.Dispose()
Write-Output "Created DOCX: $OutDocx ($((Get-Item $OutDocx).Length) bytes)"
