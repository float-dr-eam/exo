# Render the generated reference SVGs to PNG with Windows System.Drawing.
# This renderer supports only the simple SVG primitives used by our generator.
param(
    [string[]]$SvgNames = @('pcb_fsr_domestic_reference.svg', 'pcb_system_reference.svg', 'pcb_pw2815_review.svg', 'pcb_tps54560_reference.svg', 'pcb_fsr_module_connection.svg')
)
$ErrorActionPreference = 'Stop'
Add-Type -AssemblyName System.Drawing
$svgPaths = $SvgNames

function Get-Pen($element) {
    $color = [System.Drawing.ColorTranslator]::FromHtml([string]$element.stroke)
    return [System.Drawing.Pen]::new($color, [single]$element.'stroke-width')
}

foreach ($svgName in $svgPaths) {
    $svgPath = Join-Path $PSScriptRoot $svgName
    [xml]$svg = Get-Content -LiteralPath $svgPath -Raw -Encoding utf8
    $bitmap = [System.Drawing.Bitmap]::new([int]$svg.svg.width, [int]$svg.svg.height)
    $graphics = [System.Drawing.Graphics]::FromImage($bitmap)
    $graphics.SmoothingMode = [System.Drawing.Drawing2D.SmoothingMode]::AntiAlias
    $graphics.TextRenderingHint = [System.Drawing.Text.TextRenderingHint]::AntiAliasGridFit
    $graphics.Clear([System.Drawing.Color]::White)

    foreach ($element in $svg.svg.g.ChildNodes) {
        switch ($element.LocalName) {
            'rect' {
                $x = [single]$element.x; $y = [single]$element.y
                $w = [single]$element.width; $h = [single]$element.height
                $brush = [System.Drawing.SolidBrush]::new([System.Drawing.ColorTranslator]::FromHtml([string]$element.fill))
                $graphics.FillRectangle($brush, $x, $y, $w, $h)
                $brush.Dispose()
                if ($element.stroke) {
                    $pen = Get-Pen $element
                    $graphics.DrawRectangle($pen, $x, $y, $w, $h)
                    $pen.Dispose()
                }
            }
            'circle' {
                $r = [single]$element.r
                $brush = [System.Drawing.SolidBrush]::new([System.Drawing.ColorTranslator]::FromHtml([string]$element.fill))
                $graphics.FillEllipse($brush, [single]$element.cx - $r, [single]$element.cy - $r, 2*$r, 2*$r)
                $brush.Dispose()
            }
            { $_ -in 'polyline', 'polygon' } {
                [System.Drawing.PointF[]]$points = @($element.points.Split(' ', [System.StringSplitOptions]::RemoveEmptyEntries) | ForEach-Object {
                    $pair = $_.Split(',')
                    [System.Drawing.PointF]::new([single]$pair[0], [single]$pair[1])
                })
                $pen = Get-Pen $element
                if ($element.LocalName -eq 'polygon') {
                    $brush = [System.Drawing.SolidBrush]::new([System.Drawing.ColorTranslator]::FromHtml([string]$element.fill))
                    $graphics.FillPolygon($brush, $points)
                    $graphics.DrawPolygon($pen, $points)
                    $brush.Dispose()
                } else {
                    $graphics.DrawLines($pen, $points)
                }
                $pen.Dispose()
            }
            'text' {
                $style = [System.Drawing.FontStyle]::Regular
                if ($element.'font-weight' -eq 'bold') { $style = [System.Drawing.FontStyle]::Bold }
                $font = [System.Drawing.Font]::new('Microsoft YaHei', [single]$element.'font-size', $style, [System.Drawing.GraphicsUnit]::Pixel)
                $format = [System.Drawing.StringFormat]::GenericTypographic.Clone()
                $format.FormatFlags = $format.FormatFlags -bor [System.Drawing.StringFormatFlags]::NoClip
                $x = [single]$element.x
                $measure = $graphics.MeasureString([string]$element.InnerText, $font, 10000, $format)
                if ($element.'text-anchor' -eq 'middle') { $x -= $measure.Width/2 }
                if ($element.'text-anchor' -eq 'end') { $x -= $measure.Width }
                $ascent = $font.Size * $font.FontFamily.GetCellAscent($style) / $font.FontFamily.GetEmHeight($style)
                $y = [single]$element.y - $ascent
                $brush = [System.Drawing.SolidBrush]::new([System.Drawing.ColorTranslator]::FromHtml([string]$element.fill))
                $graphics.DrawString([string]$element.InnerText, $font, $brush, [System.Drawing.PointF]::new($x, $y), $format)
                $brush.Dispose(); $font.Dispose(); $format.Dispose()
            }
            default { throw "Unsupported SVG element: $($element.LocalName)" }
        }
    }
    $pngPath = [System.IO.Path]::ChangeExtension($svgPath, '.png')
    $bitmap.Save($pngPath, [System.Drawing.Imaging.ImageFormat]::Png)
    $graphics.Dispose(); $bitmap.Dispose()
    Write-Output "Rendered $([System.IO.Path]::GetFileName($pngPath))"
}
