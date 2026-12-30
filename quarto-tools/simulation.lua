local function html_escape(text)
  local escapes = {
    ["&"] = "&amp;",
    ["<"] = "&lt;",
    [">"] = "&gt;",
    ['"'] = "&quot;",
    ["'"] = "&#39;",
  }
  return (tostring(text or ""):gsub('[&<>"\']', escapes))
end

local function parse_inlines(text)
  if not text or text == "" then
    return pandoc.Inlines({})
  end
  local doc = pandoc.read(text, "markdown")
  if #doc.blocks > 0 then
    local first = doc.blocks[1]
    if first.t == "Para" or first.t == "Plain" then
      return first.content
    end
  end
  return pandoc.Inlines({ pandoc.Str(text) })
end

local function build_html_widget(demo_id, figure_path, script_path, caption_inlines, alt_text)
  return pandoc.Blocks({
    pandoc.RawBlock(
      "html",
      '<div class="sim-demo" id="' .. html_escape(demo_id) .. '">\n' ..
        '  <p class="sim-status" role="status">Interactive simulation unavailable. The static example is shown below.</p>\n' ..
        '  <figure class="sim-static">\n' ..
        '    <img src="' .. html_escape(figure_path) .. '" alt="' .. html_escape(alt_text) .. '">\n' ..
        '    <figcaption>'
    ),
    pandoc.Plain(caption_inlines),
    pandoc.RawBlock(
      "html",
      '</figcaption>\n  </figure>\n</div>\n' ..
        '<script type="module" src="' .. html_escape(script_path) .. '"></script>'
    ),
  })
end

local function build_latex_widget(figure_path, caption_inlines, alt_text, width)
  local img_attr = pandoc.Attr("", {}, {
    width = width,
    ["fig-alt"] = alt_text,
  })
  local fig = pandoc.Figure(
    pandoc.Blocks({
      pandoc.Plain({ pandoc.Image(caption_inlines, figure_path, "", img_attr) }),
    }),
    { long = pandoc.Blocks({ pandoc.Plain(caption_inlines) }) },
    pandoc.Attr()
  )
  return pandoc.Blocks({
    fig,
    pandoc.Para({ pandoc.Str("The interactive version is available in the online HTML notes.") }),
  })
end

local function is_widget_placeholder(block)
  return block.t == "Div" and block.classes:includes("sim-widget")
end

function Div(div)
  if not div.classes:includes("simulation") then
    return nil
  end

  local name = div.attributes.name
  if not name or name == "" then
    error("simulation div requires a non-empty 'name' attribute.")
  end

  local title = div.attributes.title or ("Explore " .. name)
  local pdf_title = div.attributes["pdf-title"] or title
  local caption = div.attributes.caption or ""
  local alt = div.attributes.alt or caption
  local demo_id = div.attributes["demo-id"] or (name .. "-demo")
  local figure_path = div.attributes.figure or ("../simulations/" .. name .. "/figure.png")
  local script_path = div.attributes.script or ("../simulations/" .. name .. "/simulation.js")
  local width = div.attributes.width or "90%"

  local caption_inlines = parse_inlines(caption)

  if FORMAT:match("html") then
    local widget = build_html_widget(demo_id, figure_path, script_path, caption_inlines, alt)
    local out = pandoc.Blocks({
      pandoc.RawBlock("html", '<details class="sim-example">\n<summary>'),
      pandoc.Plain(parse_inlines(title)),
      pandoc.RawBlock("html", "</summary>"),
    })
    local replaced = false
    for _, block in ipairs(div.content) do
      if is_widget_placeholder(block) then
        out:extend(widget)
        replaced = true
      else
        out:insert(block)
      end
    end
    if not replaced then
      out:extend(widget)
    end
    out:insert(pandoc.RawBlock("html", "</details>"))
    return out
  end

  if FORMAT:match("latex") then
    local latex_figure_path = div.attributes.figure or ("simulations/" .. name .. "/figure.png")
    latex_figure_path = latex_figure_path:gsub("^%.%./", "")
    local widget = build_latex_widget(latex_figure_path, caption_inlines, alt, width)
    local out = pandoc.Blocks({
      pandoc.Para({ pandoc.Strong(parse_inlines(pdf_title)) }),
    })
    local replaced = false
    for _, block in ipairs(div.content) do
      if is_widget_placeholder(block) then
        out:extend(widget)
        replaced = true
      else
        out:insert(block)
      end
    end
    if not replaced then
      out:extend(widget)
    end
    return out
  end

  return nil
end
