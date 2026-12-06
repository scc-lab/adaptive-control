function Math(el)
  if el.mathtype == "DisplayMath" and quarto.doc.is_format("latex") then
    -- Match equations consisting solely of \begin{gathered}...\end{gathered}
    local inner = el.text:match("^%s*\\begin{gathered}(.-)\\end{gathered}%s*$")
    if inner then
      return pandoc.RawInline("latex", "\\begin{gather*}" .. inner .. "\\end{gather*}")
    end
  end
end