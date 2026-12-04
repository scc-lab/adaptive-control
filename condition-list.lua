local next_list_id = 0

local function css_string(text)
  local escapes = {
    ['\\'] = '\\\\', ['"'] = '\\"', ['<'] = '\\3c ',
    ['\n'] = '\\a ', ['\r'] = '\\d ', ['\f'] = '\\c '
  }
  return text:gsub('[\\"<\n\r\f]', escapes)
end

local function latex_text(text)
  local escapes = {
    ['\\'] = '\\textbackslash{}', ['{'] = '\\{', ['}'] = '\\}',
    ['#'] = '\\#', ['$'] = '\\$', ['%'] = '\\%', ['&'] = '\\&',
    ['_'] = '\\_', ['~'] = '\\textasciitilde{}', ['^'] = '\\textasciicircum{}'
  }
  return text:gsub('[\\{}#$%%&_~^]', escapes)
end

function Div(div)
  if not div.classes:includes("list") then
    return nil
  end

  local prefix = div.attributes.prefix or "C"
  div.attributes.prefix = nil

  if FORMAT:match("html") then
    next_list_id = next_list_id + 1
    local class = "prefixed-list-" .. next_list_id
    div.classes:insert(class)
    table.insert(div.content, 1, pandoc.RawBlock("html",
      '<style>.' .. class .. ' > ol > li::marker { content: "' ..
      css_string(prefix) .. '" counter(list-item) ". "; font-weight: bold; }</style>'))
    return div
  end

  if FORMAT:match("latex") then
    local blocks = pandoc.Blocks({})
    for _, block in ipairs(div.content) do
      if block.t == "OrderedList" then
        blocks:insert(pandoc.RawBlock("latex",
          "\\begingroup\n" ..
          "\\edef\\prefixedlistcounter{enum\\romannumeral\\numexpr\\csname @enumdepth\\endcsname+1\\relax}\n" ..
          "\\expandafter\\def\\csname label\\prefixedlistcounter\\endcsname{" ..
          latex_text(prefix) .. "\\arabic{\\prefixedlistcounter}.}\n" ..
          "\\begin{enumerate}\n" ..
          "\\setcounter{\\prefixedlistcounter}{" .. (block.start - 1) .. "}"))
        for _, item in ipairs(block.content) do
          blocks:insert(pandoc.RawBlock("latex", "\\item"))
          blocks:extend(item)
        end
        blocks:insert(pandoc.RawBlock("latex", "\\end{enumerate}\n\\endgroup"))
      else
        blocks:insert(block)
      end
    end
    return blocks
  end
end
