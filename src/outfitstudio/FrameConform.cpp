/*
BodySlide and Outfit Studio
See the included LICENSE file
*/

// Outfit Studio window: conforming sliders and fixing clipping

#include "OutfitStudioFrame.h"
#include "OutfitStudioApp.h"
#include "ShapeTreeItems.h"
#include "FrameHelpers.h"
#include "GLPanel.h"
#include "components/UndoHistory.h"
#include "components/MaskOps.h"
#include "files/HkxFile.h"
#include "components/ClippingFixer.h"
#include "utils/ProjectUtil.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <iterator>
#include <map>
#include <optional>
#include <sstream>
#include <tuple>
#include <type_traits>
#include <nlohmann/json.hpp>
#include <wx/bmpbuttn.h>
#include <wx/display.h>
#include <wx/evtloop.h>
#include <wx/file.h>
#include <wx/filedlg.h>
#include <wx/scrolwin.h>
#include <wx/choice.h>
#include <wx/checkbox.h>
#include <wx/dataview.h>
#include <wx/spinctrl.h>
#include <wx/textctrl.h>
#include <wx/timer.h>

using namespace nifly;

bool OutfitStudioFrame::ShowClippingFixStrength(float& outStrength) {
	int strengthPct = 50;

	wxDialog dlg(this, wxID_ANY, _("Fix Clipping"), wxDefaultPosition, wxDefaultSize, wxDEFAULT_DIALOG_STYLE);
	auto* sizer = new wxBoxSizer(wxVERTICAL);

	auto* label = new wxStaticText(&dlg, wxID_ANY, wxString::Format(_("Strength: %d"), strengthPct));
	auto* slider = new wxSlider(&dlg, wxID_ANY, strengthPct, 1, 100);

	slider->Bind(wxEVT_SLIDER, [&](wxCommandEvent&) {
		strengthPct = slider->GetValue();
		label->SetLabel(wxString::Format(_("Strength: %d"), strengthPct));
	});

	sizer->Add(label, 0, wxALL, 10);
	sizer->Add(slider, 0, wxEXPAND | wxLEFT | wxRIGHT, 10);
	sizer->Add(dlg.CreateStdDialogButtonSizer(wxOK | wxCANCEL), 0, wxALL | wxEXPAND, 10);
	dlg.SetSizerAndFit(sizer);
	dlg.CenterOnParent();

	if (dlg.ShowModal() != wxID_OK)
		return false;

	outStrength = strengthPct / 100.0f;
	return true;
}

void OutfitStudioFrame::FixClippingForShape(const std::vector<Vector3>& bodyVerts,
											const std::vector<Triangle>& bodyTris,
											NiShape* shape,
											const std::vector<Vector3>& outfitVerts,
											const ClippingFixOptions& options,
											UndoStateProject* usp,
											const std::vector<float>& fixWeights) {
	if (!ClippingFixer::IsEligibleForFix(*project->GetWorkNif(), shape))
		return;

	std::vector<Triangle> outfitTris;
	shape->GetTriangles(outfitTris);
	if (outfitTris.empty())
		return;

	std::vector<Vector3> fixedVerts = outfitVerts;
	ClippingFixer::FixClipping(bodyVerts, bodyTris, fixedVerts, outfitTris, options);

	UndoStateShape uss;
	uss.shapeName = shape->name.get();

	for (size_t i = 0; i < outfitVerts.size(); i++) {
		// Masked vertices keep their place, a soft mask border blends into the fix
		Vector3 diff = fixedVerts[i] - outfitVerts[i];
		if (i < fixWeights.size())
			diff *= fixWeights[i];

		if (diff.IsZero(true))
			continue;

		uss.pointStartState[i] = Mesh::TransformPosNifToMesh(outfitVerts[i]);
		uss.pointEndState[i] = Mesh::TransformPosNifToMesh(outfitVerts[i] + diff);
	}

	if (!uss.pointStartState.empty())
		usp->usss.push_back(std::move(uss));
}

namespace {
// Keep camera drags local to the preview. Normal viewport handlers can also
// change the selection, move a pivot, start a stroke or open a context menu.
class SqueezeCamera final : public wxEventBlocker {
    wxGLPanel& panel;
    wxPoint previous;
    int drag = wxMOUSE_BTN_NONE;

public:
    explicit SqueezeCamera(wxGLPanel& viewport) : wxEventBlocker(&viewport, wxEVT_CONTEXT_MENU), panel(viewport) {}
    ~SqueezeCamera() override {
        if (drag && panel.HasCapture())
            panel.ReleaseMouse();
    }

    bool ProcessEvent(wxEvent& event) override {
        if (event.GetEventType() == wxEVT_MOUSE_CAPTURE_LOST) {
            drag = wxMOUSE_BTN_NONE;
            return true;
        }
        auto* mouse = dynamic_cast<wxMouseEvent*>(&event);
        if (!mouse)
            return wxEventBlocker::ProcessEvent(event);

        const auto pos = mouse->GetPosition();
        if (mouse->ButtonDown() && !drag && (mouse->RightDown() || mouse->MiddleDown())) {
            previous = pos;
            drag = mouse->GetButton();
            panel.CaptureMouse();
            return true;
        }
        if (drag && mouse->ButtonUp(drag)) {
            drag = wxMOUSE_BTN_NONE;
            if (panel.HasCapture())
                panel.ReleaseMouse();
            return true;
        }
        if (mouse->GetEventType() == wxEVT_MOUSEWHEEL && mouse->GetWheelRotation())
            panel.gls.DollyCamera(mouse->GetWheelRotation());
        else if (drag && mouse->Dragging() && pos != previous) {
            const auto delta = pos - previous;
            previous = pos;
            if (drag == wxMOUSE_BTN_MIDDLE && mouse->ShiftDown())
                panel.gls.DollyCamera(delta.y);
            else if (drag == wxMOUSE_BTN_MIDDLE || mouse->ShiftDown())
                panel.gls.PanCamera(delta.x, delta.y);
            else {
                panel.gls.TurnTableCamera(delta.x);
                panel.gls.PitchCamera(delta.y);
            }
        }
        else
            return true;
        panel.UpdateTransformTool();
        panel.UpdatePivot();
        panel.Render();
        return true;
    }
};

// Leave the canvas and view controls active while keeping all editing
// commands blocked. The usual handlers keep the menu and toolbars in sync.
int RunSqueezeDialog(wxDialog& dialog, wxGLPanel& canvas, wxGUIEventLoop& loop) {
    auto* frame = static_cast<OutfitStudioFrame*>(dialog.GetParent());
    wxWindowDisabler otherWindows(&dialog, frame);
    const int perspective = XRCID("btnViewPerspective");
    const int wireframe = XRCID("btnShowWireframe");
    const std::array<int, 5> views{XRCID("btnViewFront"), XRCID("btnViewBack"), XRCID("btnViewLeft"), XRCID("btnViewRight"), perspective};
    auto viewCommand = [=](int id) { return id == wireframe || std::find(views.begin(), views.end(), id) != views.end(); };
    wxEventBlocker commands(frame, wxEVT_CONTEXT_MENU);
    commands.Bind(wxEVT_MENU, [viewCommand](wxCommandEvent& e) {
        if (viewCommand(e.GetId()))
            e.Skip();
    });
    commands.Bind(wxEVT_CLOSE_WINDOW, [&](wxCloseEvent& e) {
        if (e.CanVeto())
            e.Veto();
        dialog.Raise();
    });
    SqueezeCamera camera(canvas);
    auto cancel = [&]() { loop.ScheduleExit(wxID_CANCEL); };
    auto viewKey = [=](wxKeyEvent& e) {
        const int key = e.GetKeyCode();
        int id;
        if (key == 'W' && e.GetModifiers() == wxMOD_NONE)
            id = wireframe;
        else if (e.GetModifiers() == wxMOD_SHIFT) {
            // CHAR_HOOK may report a shifted symbol instead of the digit.
            constexpr std::array<int, 5> shifted{'!', '@', '#', '$', '%'};
            const auto index = key >= '1' && key <= '5' ? key - '1' : std::find(shifted.begin(), shifted.end(), key) - shifted.begin();
            if (index == static_cast<int>(views.size()))
                return false;
            id = views[index];
        }
        else
            return false;
        if (!e.IsAutoRepeat()) {
            wxCommandEvent command(wxEVT_MENU, id);
            if (id == perspective || id == wireframe)
                command.SetInt(!frame->menuBar->IsChecked(id));
            frame->GetEventHandler()->ProcessEvent(command);
        }
        return true;
    };
    dialog.Bind(wxEVT_CHAR_HOOK, [viewKey](wxKeyEvent& e) {
        if (!viewKey(e))
            e.Skip();
    });
    auto keys = [=](wxKeyEvent& e) {
        if (!viewKey(e) && e.GetKeyCode() == WXK_ESCAPE)
            cancel();
    };
    commands.Bind(wxEVT_CHAR_HOOK, keys);
    camera.Bind(wxEVT_CHAR_HOOK, keys);
    camera.Block(wxEVT_KEY_DOWN);
    camera.Block(wxEVT_KEY_UP);
    dialog.Bind(wxEVT_CLOSE_WINDOW, [cancel](wxCloseEvent&) { cancel(); });
    dialog.Bind(wxEVT_BUTTON, [cancel](wxCommandEvent&) { cancel(); }, wxID_CANCEL);
    auto* menu = frame->GetMenuBar();
    std::vector<size_t> disabledMenus;
    for (size_t i = 0; menu && i < menu->GetMenuCount(); ++i)
        if (menu->IsEnabledTop(i)) {
            menu->EnableTop(i, false);
            disabledMenus.push_back(i);
        }
    std::vector<wxWindow*> disabled;
    auto disable = [&](wxWindow* control) {
        if (control->IsThisEnabled()) {
            control->Disable();
            disabled.push_back(control);
        }
    };
    for (wxWindow* child = &canvas; child != frame; child = child->GetParent())
        for (auto* sibling : child->GetParent()->GetChildren())
            if (sibling != child && !sibling->IsTopLevel() && sibling != frame->toolBarV && sibling != frame->toolBarH)
                disable(sibling);

    std::vector<std::pair<wxToolBar*, int>> disabledTools;
    for (auto* bar : {frame->toolBarV, frame->toolBarH}) {
        if (!bar)
            continue;
        for (size_t i = 0; i < bar->GetToolsCount(); ++i) {
            auto* tool = bar->GetToolByPos(static_cast<int>(i));
            if (tool->IsButton() && tool->IsEnabled() && !viewCommand(tool->GetId())) {
                bar->EnableTool(tool->GetId(), false);
                disabledTools.emplace_back(bar, tool->GetId());
            }
            else if (tool->IsControl()) {
                auto* control = tool->GetControl();
                if (control != frame->cbDepthClip && control != frame->fovSlider && control->GetId() != XRCID("fovLabel"))
                    disable(control);
            }
        }
    }
    dialog.Show();
    const int result = loop.Run();
    dialog.Hide();
    for (const auto& [bar, id] : disabledTools)
        bar->EnableTool(id, true);
    for (auto i : disabledMenus)
        menu->EnableTop(i, true);
    for (auto* control : disabled)
        control->Enable();
    return result;
}

// The slider pose stays fixed while the dialog is open. Keep the original
// positions and only compute normals if the heatmap is requested.
struct SqueezePreviewShape {
    NiShape* shape = nullptr;
    Mesh* mesh = nullptr;
    std::vector<Vector3> original, normals;
    std::unique_ptr<Vector3[]> savedColors;
    bool savedOverride = false, savedAlpha = false, coloring = false;

    void StartColors() {
        if (!coloring) {
            coloring = true;
            savedColors = std::move(mesh->vcolors);
            savedOverride = mesh->overrideVertexColors;
            savedAlpha = mesh->vertexAlpha;
            mesh->vcolors = std::make_unique<Vector3[]>(mesh->nVerts);
            mesh->overrideVertexColors = true;
            mesh->vertexAlpha = false;
        }
        mesh->ColorFill({.5f, .5f, .5f});
    }

    void ShowHeatmap(const UndoStateShape& change, const std::vector<float>* pressure, float gain) {
        if (!pressure && normals.empty()) {
            std::vector<Triangle> tris;
            shape->GetTriangles(tris);
            normals = ClippingFixer::OutwardVertexNormals(original, tris);
        }
        const Vector3 gray(.5f, .5f, .5f);
        auto paint = [&](size_t i, float distance) {
            const Vector3 color = distance < 0 ? Vector3(1, 0, 0) : Vector3(0, 1, 0);
            mesh->vcolors[i] = gray + (color - gray) * std::sqrt(std::min(1.0f, std::abs(distance) * gain));
        };
        if (pressure) {
            for (size_t i = 0; i < pressure->size(); i++)
                if ((*pressure)[i] != 0)
                    paint(i, (*pressure)[i]);
        }
        else {
            for (const auto& [i, delta] : change.restDiffs)
                paint(i, delta.dot(normals[i]));
        }
    }

    void RestoreColors() {
        if (!coloring)
            return;
        coloring = false;
        mesh->vcolors = std::move(savedColors);
        mesh->overrideVertexColors = savedOverride;
        mesh->vertexAlpha = savedAlpha;
        mesh->QueueUpdate(Mesh::UpdateType::VertexColors);
    }
};

// A transient render mesh keeps the project and reference topology untouched.
// Hide just the covered faces in the draw buffer so the reference cannot
// obscure an inward groove, even with both clearance options disabled.
struct SqueezePatchPreview {
    SqueezePreviewShape skin;
    Mesh* reference = nullptr;
    std::unique_ptr<Triangle[]> originalFaces;

    void Show(GLSurface& view, Mesh& body, const SqueezePatch& plan, float scale) {
        if (!body.renderTris || !view.SetContext())
            return;
        reference = &body;
        originalFaces = std::move(body.renderTris);
        body.renderTris = std::make_unique<Triangle[]>(body.nTris);
        for (int i = 0; i < body.nTris; ++i) {
            const auto& t = originalFaces[i];
            if (!plan.keep[t.p1] || !plan.keep[t.p2] || !plan.keep[t.p3])
                body.renderTris[i] = t;
        }
        body.QueueUpdate(Mesh::UpdateType::Indices);

        auto m = std::make_unique<Mesh>();
        m->material = body.material;
        m->prop = body.prop;
        m->color = body.color;
        m->textured = body.textured;
        m->modelSpace = body.modelSpace;
        m->emissive = body.emissive;
        m->specular = body.specular;
        m->backlight = body.backlight;
        m->backlightMap = body.backlightMap;
        m->rimlight = body.rimlight;
        m->softlight = body.softlight;
        m->glowmap = body.glowmap;
        m->greyscaleColor = body.greyscaleColor;
        m->faceTint = body.faceTint;
        m->cubemap = body.cubemap;
        m->alphaFlags = body.alphaFlags;
        m->alphaThreshold = body.alphaThreshold;
        m->tintType = body.tintType;
        m->vertexColors = body.vertexColors;
        m->vertexAlpha = body.vertexAlpha;
        m->doublesided = body.doublesided;
        m->cullMode = body.cullMode;
        m->sfLayered = body.sfLayered;
        m->sfRenderData = body.sfRenderData;
        m->pbr = body.pbr;
        m->SetXformMeshToModel(body.xformMeshToModel);
        m->nVerts = static_cast<int>(plan.parents.size());
        m->nTris = static_cast<int>(plan.triangles.size());
        m->tris = std::make_unique<Triangle[]>(m->nTris);
        std::copy(plan.triangles.begin(), plan.triangles.end(), m->tris.get());
        m->verts = std::make_unique<Vector3[]>(m->nVerts);
        m->norms = std::make_unique<Vector3[]>(m->nVerts);
        m->tangents = std::make_unique<Vector3[]>(m->nVerts);
        m->bitangents = std::make_unique<Vector3[]>(m->nVerts);
        for (int i = 0; i < m->nVerts; ++i)
            m->verts[i] = Mesh::TransformPosNifToMesh(plan.positions[i] + plan.deltas[i] * scale);
        auto interpolate = [&](const auto& src, auto& dst) {
            if (!src)
                return;
            using T = typename std::decay_t<decltype(src)>::element_type;
            dst = std::make_unique<T[]>(m->nVerts);
            for (int i = 0; i < m->nVerts; ++i) {
                const auto [a, b] = plan.parents[i];
                dst[i] = (src[a] + src[b]) * .5f;
            }
        };
        interpolate(body.texcoord, m->texcoord);
        interpolate(body.texcoord2, m->texcoord2);
        interpolate(body.vcolors, m->vcolors);
        interpolate(body.valpha, m->valpha);
        interpolate(body.mask, m->mask);
        interpolate(body.weight, m->weight);
        m->SmoothNormals();
        m->CreateBuffers();
        skin.mesh = m.get();
        view.AddMesh(m.release());
        view.UpdateShaders(skin.mesh);
    }

    void Clear(GLSurface& view) {
        if (!reference)
            return;
        reference->renderTris = std::move(originalFaces);
        reference->QueueUpdate(Mesh::UpdateType::Indices);
        reference = nullptr;
        view.DeleteMesh(skin.mesh);
        skin = {};
    }
};

// Contact and poke-through are complementary: a large outfit triangle can
// cross the skin even if all three of its vertices clear it.
void ShowSqueezeClipping(SqueezePreviewShape& reference, SqueezePreviewShape& skin, const SqueezePatch& plan,
                         float scale, std::vector<SqueezePreviewShape>& outfits) {
    auto body = reference.original;
    std::vector<Triangle> faces;
    reference.shape->GetTriangles(faces);
    if (skin.mesh) {
        for (const auto& [i, delta] : plan.bodyDiffs)
            body[i] += delta * scale;
    }
    else {
        for (size_t i = 0; i < body.size(); ++i)
            body[i] = Mesh::TransformPosMeshToNif(reference.mesh->verts[i]);
    }
    const float sign = ClippingFixer::OutwardSign(body, faces);
    ClippingFixer::DistanceSurface bodySurface(body, faces, sign);
    constexpr float tolerance = .001f;
    constexpr float reach = 10.f;
    const Vector3 red(1, 0, 0);
    auto check = [&](SqueezePreviewShape& target, const std::vector<Vector3>& points, const std::vector<Triangle>& tris,
                     ClippingFixer::DistanceSurface& surface) {
        auto normals = ClippingFixer::OutwardVertexNormals(points, tris, sign);
        std::vector<Vector3> hidden;
        for (auto& outfit : outfits) {
            std::vector<Triangle> clothFaces;
            outfit.shape->GetTriangles(clothFaces);
            const auto distances = surface.Measure(outfit.original, reach);
            for (size_t i = 0; i < distances.size(); ++i)
                if (distances[i] < -tolerance) {
                    outfit.mesh->vcolors[i] = red;
                    hidden.push_back(outfit.original[i]);
                }
            const auto pokes = ClippingFixer::BodyPokeThrough(points, tris, outfit.original, clothFaces, reach, &normals);
            for (size_t i = 0; i < pokes.size(); ++i)
                if (pokes[i].depth > tolerance)
                    target.mesh->vcolors[i] = red;
        }
        // A thin strap can disappear between the skin vertices. Mark the
        // nearest corner on the visible side as well as the buried vertex.
        for (const auto& hit : MeshAnalysis::ClosestSurfacePoints(points, tris, hidden, reach)) {
            if (hit.triangle < 0)
                continue;
            const auto& t = tris[hit.triangle];
            const auto v = hit.u >= hit.v && hit.u >= hit.w ? t.p1 : (hit.v >= hit.w ? t.p2 : t.p3);
            target.mesh->vcolors[v] = red;
        }
    };
    check(reference, body, faces, bodySurface);
    if (!skin.mesh)
        return;
    auto patch = plan.positions;
    for (size_t i = 0; i < patch.size(); ++i)
        patch[i] += plan.deltas[i] * scale;
    const auto clearance = bodySurface.Measure(patch, reach);
    for (size_t i = 0; i < patch.size(); ++i)
        if (scale > 0 && clearance[i] < -tolerance && !plan.deltas[i].IsZero())
            skin.mesh->vcolors[i] = {1, .45f, 0};
    ClippingFixer::DistanceSurface patchSurface(patch, plan.triangles, sign);
    check(skin, patch, plan.triangles, patchSurface);
}

void DrawSqueezeLattice(GLSurface& view, Mesh& body, const SqueezeLattice& cage) {
    const auto& grid = cage.grid;
    Mesh box;
    box.nVerts = cage.mirrorX ? 16 : 8;
    box.verts = std::make_unique<Vector3[]>(box.nVerts);
    std::vector<Edge> edges;
    for (int i = 0; i < box.nVerts; i++) {
        Vector3 p;
        for (int axis = 0; axis < 3; axis++) {
            const int bit = 1 << axis;
            p[axis] = (i & bit ? .5f : -.5f) * grid.dimensions[axis];
            if (!(i & bit))
                edges.emplace_back(i, i | bit);
        }
        auto vertex = grid.center + grid.rotation * p;
        if (i >= 8)
            vertex = cage.Reflect(vertex);
        box.verts[i] = body.TransformPosMeshToModel(Mesh::TransformPosNifToMesh(vertex));
    }
    view.AddVisEdges(&box, edges, "SqueezeLattice", {.2f, .75f, 1.0f});
}
}

void OutfitStudioFrame::OnSliderSqueeze(wxCommandEvent& WXUNUSED(event)) {
    CloseBrushSettings();
    NiShape* body = project->GetBaseShape();
    std::vector<NiShape*> shapes;
    for (auto* item : selectedItems) {
        NiShape* shape = item ? item->GetShape() : nullptr;
        if (shape && shape != body)
            shapes.push_back(shape);
    }
    if (!body || shapes.empty()) {
        wxMessageBox(_("Set the body as the reference and select the outfit shapes to squeeze it."), _("Squeeze"), wxOK | wxICON_INFORMATION, this);
        return;
    }
    if (editor.bEditSlider || project->bPose || !GetBusyReason().empty()) {
        wxMessageBox(_("Finish playback, leave slider edit mode and clear any preview pose first."), _("Squeeze"), wxOK | wxICON_INFORMATION, this);
        return;
    }

    if (!glView->GetMesh(body->name.get()) || std::any_of(shapes.begin(), shapes.end(), [&](NiShape* s) { return !glView->GetMesh(s->name.get()); })) {
        wxMessageBox(_("The reference and selected shapes must be loaded in the viewport."), _("Squeeze"), wxOK | wxICON_WARNING, this);
        return;
    }
    wxDialog dlg(this, XRCID("dlgSqueeze"), _("Squeeze"), wxDefaultPosition, wxDefaultSize, wxDEFAULT_DIALOG_STYLE | wxRESIZE_BORDER);
    auto* layout = new wxBoxSizer(wxVERTICAL);
    auto* header = new wxBoxSizer(wxHORIZONTAL);
    auto* reference = new wxStaticText(&dlg, wxID_ANY, wxString::Format(_("Reference: %s"), wxString::FromUTF8(body->name.get())),
                                       wxDefaultPosition, wxDefaultSize, wxST_ELLIPSIZE_END);
    reference->SetMinSize(wxSize(1, -1));
    header->Add(reference, 1, wxALIGN_CENTER_VERTICAL | wxRIGHT, 5);
    auto* load = new wxButton(&dlg, wxID_ANY, _("Load preset..."), wxDefaultPosition, wxDefaultSize, wxBU_EXACTFIT);
    auto* save = new wxButton(&dlg, wxID_ANY, _("Save preset..."), wxDefaultPosition, wxDefaultSize, wxBU_EXACTFIT);
    header->Add(load);
    header->Add(save, 0, wxLEFT, 5);
    layout->Add(header, 0, wxALL | wxEXPAND, 8);
    // Keep the three choices aligned with their shape, even when scrolling.
    enum { PressColumn = 1, MoveColumn, ThinColumn };
    auto* roles = new wxDataViewListCtrl(&dlg, wxID_ANY, wxDefaultPosition, dlg.FromDIP(wxSize(360, 122)));
    auto* shapeColumn = roles->AppendTextColumn(_("Shape"), wxDATAVIEW_CELL_INERT, dlg.FromDIP(150));
    int toggleWidth = 0;
    for (const auto& label : {_("Press"), _("Move"), _("Thin straps")}) {
        const int width = roles->GetTextExtent(label).x + dlg.FromDIP(22);
        roles->AppendToggleColumn(label, wxDATAVIEW_CELL_ACTIVATABLE, width, wxALIGN_CENTER, 0);
        toggleWidth += width;
    }
    roles->Bind(wxEVT_SIZE, [roles, shapeColumn, toggleWidth](wxSizeEvent& event) {
        shapeColumn->SetWidth(std::max(roles->FromDIP(100), roles->GetClientSize().x - toggleWidth - roles->FromDIP(20)));
        event.Skip();
    });
    roles->SetToolTip(_("Press creates pressure on the body or skin patch. Move makes a shape follow the squeeze. Masked vertices stay fixed. "
                        "Use Thin straps with Press to strengthen narrow contact. Click a checkbox column header to toggle all rows."));
    for (auto* shape : shapes)
        roles->AppendItem({wxVariant(wxString::FromUTF8(shape->name.get())), wxVariant(true), wxVariant(true), wxVariant(false)});
    layout->Add(roles, 1, wxEXPAND | wxLEFT | wxRIGHT, 10);

    // Keep the preview controls and actions accessible on short displays.
    auto* panel = new wxScrolledWindow(&dlg, wxID_ANY, wxDefaultPosition, wxDefaultSize, wxVSCROLL | wxTAB_TRAVERSAL);
    panel->SetScrollRate(0, dlg.FromDIP(16));
    auto* controls = new wxBoxSizer(wxVERTICAL);
    panel->SetSizer(controls);
    layout->Add(panel, 0, wxEXPAND);
    const auto resetIcon = wxBitmapBundle::FromSVG(R"svg(<svg xmlns="http://www.w3.org/2000/svg" width="16" height="16" viewBox="0 0 16 16">
        <path d="M2 3v4h4M2 7a6 6 0 1 1 1 5" stroke="#8895a3" stroke-width="1.8" stroke-linecap="round" stroke-linejoin="round" fill="none"/>
    </svg>)svg", wxSize(14, 14));
    auto resetButton = [&](wxWindow* parent, wxSizer* row, const wxString& label, auto action) {
        auto* button = new wxBitmapButton(parent, wxID_ANY, resetIcon, wxDefaultPosition, dlg.FromDIP(wxSize(20, 20)), wxBORDER_NONE);
        button->SetName(wxString::Format(_("Reset %s"), label));
        button->SetToolTip(button->GetName());
        button->Bind(wxEVT_BUTTON, [action](wxCommandEvent&) { action(); });
        row->Add(button, 0, wxALIGN_CENTER_VERTICAL | wxLEFT, 2);
        return button;
    };
    wxTimer timer(&dlg);
    auto* automatic = new wxCheckBox(&dlg, wxID_ANY, _("Auto preview"));
    auto* stats = new wxStaticText(&dlg, wxID_ANY, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxST_NO_AUTORESIZE | wxST_ELLIPSIZE_END);
    stats->SetMinSize(wxSize(1, stats->GetCharHeight()));
    auto* note = new wxStaticText(&dlg, wxID_ANY, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxST_NO_AUTORESIZE);
    auto fitDialog = [&]() {
        panel->SetMinSize(wxSize(1, 1));
        const auto size = controls->GetMinSize();
        const auto screen = wxDisplay(&dlg).GetClientArea();
        const int available = screen.height - layout->GetMinSize().y - dlg.FromDIP(65);
        const int scroll = size.y > available ? wxSystemSettings::GetMetric(wxSYS_VSCROLL_X, panel) : 0;
        panel->SetMinSize(wxSize(size.x + scroll, std::min(size.y, std::max(dlg.FromDIP(90), available))));
        const int oldWidth = dlg.GetSize().x;
        layout->SetSizeHints(&dlg);
        if (dlg.IsShown()) {
            const auto pos = dlg.GetPosition();
            dlg.SetSize(std::min(pos.x, screen.GetRight() - std::max(oldWidth, dlg.GetSize().x)),
                        std::min(pos.y, screen.GetBottom() - dlg.GetSize().y), std::max(oldWidth, dlg.GetSize().x), dlg.GetSize().y);
        }
        dlg.Layout();
        panel->FitInside();
    };
    // Wrap a fresh copy at the narrowest dialog width. Static text must
    // not resize itself between layout passes when a preview finishes.
    wxString hint, message;
    auto showNote = [&](const wxString& text, bool refit = true) {
        if (message == text)
            return;
        message = text;
        note->SetLabelText(text);
        note->Wrap(roles->GetMinSize().x - 4);
        const int previous = note->GetMinSize().y;
        note->SetMinSize(wxSize(1, -1));
        note->InvalidateBestSize();
        const int height = std::max(note->GetBestSize().y, 2 * note->GetCharHeight());
        note->SetMinSize(wxSize(1, height));
        if (refit && height != previous && dlg.IsShown())
            fitDialog();
    };
    auto schedule = [&]() {
        showNote(hint);
        if (!stats->GetLabel().empty())
            stats->SetLabel(wxEmptyString);
        if (automatic->IsChecked())
            timer.StartOnce(180);
    };
    std::map<std::string, wxSpinCtrlDouble*> spins;
    auto number = [&](wxBoxSizer* row, const std::string& key, const wxString& label, double value, double low, double high,
                      double step, int digits = 2, int size = 68) {
        auto* spin = new wxSpinCtrlDouble(panel, wxID_ANY, wxEmptyString, wxDefaultPosition, dlg.FromDIP(wxSize(size, -1)),
                                          wxSP_ARROW_KEYS, low, high, value, step);
        spin->SetDigits(digits);
        spins.emplace(key, spin);
        row->Add(spin, 1, wxEXPAND);
        auto* button = resetButton(panel, row, label, [&, spin, value]() {
            if (spin->GetValue() != value) {
                spin->SetValue(value);
                schedule();
            }
        });
        button->Bind(wxEVT_UPDATE_UI, [spin](wxUpdateUIEvent& e) { e.Enable(spin->IsEnabled()); });
        return spin;
    };
    MeshDeform::ContactMorphOptions options;
    auto* fields = new wxFlexGridSizer(2, 4, 6);
    fields->AddGrowableCol(1);
    fields->Add(new wxStaticText(panel, wxID_ANY, _("Pressure area")), 0, wxALIGN_CENTER_VERTICAL);
    auto* area = new wxChoice(panel, wxID_ANY);
    area->Append(_("Whole surface"));
    area->Append(_("Open edges"));
    area->Append(_("Unmasked area"));
    area->Append(_("Automatic cuffs"));
    area->Append(_("Automatic breasts"));
    area->Append(_("Lattice"));
    area->SetSelection(0);
    area->SetToolTip(_("Masks apply per vertex in every mode. Unpainted shapes remain available. "
                       "Whole surface uses fully available triangles. Unmasked area also includes the free part of partially masked triangles. "
                       "Automatic breasts uses breast weights and garment contact to shape cups and straps. "
                       "Automatic cuffs finds the top of sleeves and stockings using upper arm or thigh weights. "
                       "Lattice fits a box around the pressing shapes and limits the spread of contact. "
                       "Open edges uses twice the depth falloff width around the original garment edges."));
    fields->Add(area, 0, wxEXPAND);
    auto field = [&](const char* key, const wxString& label, double value, double minimum, bool integer = false) {
        fields->Add(new wxStaticText(panel, wxID_ANY, label), 0, wxALIGN_CENTER_VERTICAL);
        auto* row = new wxBoxSizer(wxHORIZONTAL);
        fields->Add(row, 0, wxEXPAND);
        return number(row, key, label, value, minimum, integer ? 100 : 10, integer ? 1 : .05, integer ? 0 : 2);
    };
    auto* depth = field("depth", _("Depth"), options.depth, 0.01);
    auto* width = field("depthWidth", _("Depth falloff width"), options.depthWidth, 0.05);
    auto* bulge = field("bulge", _("Edge bulge"), options.bulge, 0.0);
    fields->Add(new wxStaticText(panel, wxID_ANY, _("Bulge (%)")), 0, wxALIGN_CENTER_VERTICAL);
    auto* bulgeRow = new wxBoxSizer(wxHORIZONTAL);
    auto bulgeSide = [&](const char* key, const wxString& label, float scale) {
        bulgeRow->Add(new wxStaticText(panel, wxID_ANY, label), 0, wxALIGN_CENTER_VERTICAL | wxRIGHT, 3);
        return number(bulgeRow, key, label, 100 * scale, 0, 200, 5, 0, 52);
    };
    auto* upper = bulgeSide("upper", _("Upper"), options.upperBulge);
    bulgeRow->AddSpacer(6);
    auto* lower = bulgeSide("lower", _("Lower"), options.lowerBulge);
    upper->SetToolTip(_("Scale the bulge above the garment. 100% keeps the Edge bulge setting."));
    lower->SetToolTip(_("Scale the bulge below the garment. Automatic cuffs have only an upper rim."));
    fields->Add(bulgeRow, 0, wxEXPAND);
    auto* bulgeWidth = field("bulgeWidth", _("Bulge width"), options.bulgeWidth, 0.05);
    auto* contact = field("contact", _("Contact distance"), options.contactDistance, 0.01);
    auto* tent = field("tent", _("Gap under fabric"), options.tentDistance, 0.0);
    auto* radius = field("radius", _("Smoothing radius"), 2.5, 0.05);
    auto* passes = field("smoothing", _("Smoothing passes"), options.smoothing, 0, true);
    passes->SetToolTip(_("Number of contact smoothing iterations. Zero skips this step. Automatic cuffs and breasts use their own smoothing."));
    controls->Add(fields, 0, wxALL | wxEXPAND, 10);

    SqueezeLattice cage;
    auto* cageFields = new wxFlexGridSizer(2, 4, 6);
    cageFields->AddGrowableCol(1);
    std::vector<wxSpinCtrlDouble*> cageSpins;
    auto cageRow = [&](const char* key, const wxString& label, int count, double value, double low, double high, double step) {
        cageFields->Add(new wxStaticText(panel, wxID_ANY, label), 0, wxALIGN_CENTER_VERTICAL);
        auto* row = new wxBoxSizer(wxHORIZONTAL);
        for (int i = 0; i < count; i++) {
            const auto suffix = count == 1 ? "" : std::to_string(i);
            const auto axis = count == 1 ? label : wxString::Format(_("%s (axis %d)"), label, i + 1);
            cageSpins.push_back(number(row, key + suffix, axis, value, low, high, step, 2, 61));
        }
        cageFields->Add(row, 0, wxEXPAND);
    };
    cageRow("expansion", _("Lattice expansion"), 1, cage.expansion, 0, 100, .1);
    cageRow("falloff", _("Exterior falloff"), 1, cage.falloff, .01, 100, .1);
    cageRow("offset", _("Offset XYZ"), 3, 0, -1000, 1000, .1);
    cageRow("degrees", _("Degrees XYZ"), 3, 0, -360, 360, 1);
    cageRow("scale", _("Scale UVW"), 3, 1, .01, 10, .05);
    auto* showCage = new wxCheckBox(panel, wxID_ANY, _("Show lattice"));
    showCage->SetValue(true);
    showCage->SetToolTip(_("Preview the full-strength box. Expansion adds space on each side before scaling. "
                           "Outside the box, movement fades to zero over the exterior falloff distance."));
    cageFields->Add(showCage);
    auto* mirrorX = new wxCheckBox(panel, wxID_ANY, _("X Mirror"));
    mirrorX->SetToolTip(_("Fit one side and reflect its lattice across world X = 0. Each side uses its own contact and masks."));
    cageFields->Add(mirrorX);
    controls->Add(cageFields, 0, wxLEFT | wxRIGHT | wxBOTTOM | wxEXPAND, 10);
    controls->Hide(cageFields);
    auto useLattice = [&]() { return static_cast<SqueezeArea>(area->GetSelection()) == SqueezeArea::Lattice; };

    auto* patch = new wxCheckBox(panel, wxID_ANY, _("Generate skin patch"));
    patch->SetToolTip(_("Preview and Create Slider use the same subdivided patch. It keeps both squeeze and bulge in every pressure area."));
    auto* previewBody = new wxCheckBox(panel, wxID_ANY, _("Preview body"));
    previewBody->Disable();
    previewBody->SetToolTip(_("Show the underlying reference instead of the patch preview. The heatmap always shows the original pressure."));
    auto* patchRow = new wxBoxSizer(wxHORIZONTAL);
    patchRow->Add(patch, 0, wxRIGHT, 10);
    patchRow->Add(previewBody);
    controls->Add(patchRow, 0, wxLEFT | wxRIGHT | wxBOTTOM, 10);

    auto* patchFields = new wxFlexGridSizer(3, 5, 10);
    patchFields->AddGrowableCol(2);
    auto patchField = [&](const char* key, wxCheckBox* check, const wxString& label, double value, double minimum) {
        patchFields->Add(check, 0, wxALIGN_CENTER_VERTICAL);
        patchFields->Add(new wxStaticText(panel, wxID_ANY, label), 0, wxALIGN_CENTER_VERTICAL);
        auto* row = new wxBoxSizer(wxHORIZONTAL);
        auto* spin = number(row, key, label, value, minimum, 10, .01);
        spin->Disable();
        patchFields->Add(row, 0, wxEXPAND);
        return spin;
    };
    auto* compensate = new wxCheckBox(panel, wxID_ANY, _("Compensate squeeze"));
    auto* extraLift = patchField("extraLift", compensate, _("Extra lift"), options.extraLift, -10);
    compensate->SetToolTip(_("Lift the patch and the shapes checked under Move together to reduce clipping with the original body."));
    extraLift->SetToolTip(_("Add to the automatic lift in NIF units. Negative values reduce it. Zero uses the measured depth."));
    auto* affectBody = new wxCheckBox(panel, wxID_ANY, _("Affect original body"));
    auto* bodyGap = patchField("bodyGap", affectBody, _("Body gap"), options.bodyGap, 0);
    affectBody->SetToolTip(_("Move the original body inward only where it would poke through the patch or leave too little gap."));
    bodyGap->SetToolTip(_("Inward gap in NIF units at full strength. The body recedes further where its triangles span a crease."));
    constexpr double defaultCutoff = .05;
    auto* trimPatch = new wxCheckBox(panel, wxID_ANY, _("Trim skin patch"));
    auto* patchCutoff = patchField("patchCutoff", trimPatch, _("Min. movement"), defaultCutoff, .01);
    trimPatch->SetToolTip(_("Keep whole faces around the squeeze and bulge. Compensation keeps extra space to fade the lift into the fixed rim."));
    patchCutoff->SetToolTip(_("Minimum movement in NIF units at full strength, before compensation. Raise to trim more. Lower to keep subtle bulges."));
    controls->Add(patchFields, 0, wxLEFT | wxRIGHT | wxBOTTOM | wxEXPAND, 10);
    controls->Hide(patchFields);
    auto* strengthRow = new wxBoxSizer(wxHORIZONTAL);
    auto* strength = new wxSlider(&dlg, wxID_ANY, 100, 0, 100);
    strength->SetToolTip(_("Preview slider strength only. Create Slider always saves the full squeeze."));
    auto* percent = new wxStaticText(&dlg, wxID_ANY, "100%");
    percent->SetMinSize(percent->GetBestSize());
    strengthRow->Add(new wxStaticText(&dlg, wxID_ANY, _("Preview strength")), 0, wxALIGN_CENTER_VERTICAL);
    strengthRow->Add(strength, 1, wxALIGN_CENTER_VERTICAL | wxLEFT | wxRIGHT, 5);
    strengthRow->Add(percent, 0, wxALIGN_CENTER_VERTICAL);
    layout->Add(strengthRow, 0, wxEXPAND | wxLEFT | wxRIGHT | wxBOTTOM, 8);
    auto* display = new wxBoxSizer(wxHORIZONTAL);
    enum { Normal, Heatmap, Affected, Clipping };
    auto* visual = new wxChoice(&dlg, wxID_ANY);
    visual->Append(_("Normal"));
    visual->Append(_("Heatmap"));
    visual->Append(_("Affected vertices"));
    visual->Append(_("Clipping"));
    visual->SetSelection(Normal);
    visual->SetToolTip(_("In the viewport, drag right to orbit, drag middle to pan and scroll to zoom. "
                         "The skin heatmap shows pressure before compensation. Red is inward and green is outward. Yellow highlights affected vertices. "
                         "Clipping marks penetration in red and skin patch clearance problems in orange."));
    auto* sensitivity = new wxSpinCtrlDouble(&dlg, wxID_ANY, wxEmptyString, wxDefaultPosition, dlg.FromDIP(wxSize(66, -1)),
                                             wxSP_ARROW_KEYS, .1, 100, 1, .1);
    sensitivity->SetDigits(1);
    sensitivity->SetToolTip(_("Heatmap sensitivity. At 1x, full color represents one NIF unit. Increase to see small movements."));
    automatic->SetToolTip(_("Preview after you change a setting. Show Original pauses the preview until the next change."));
    display->Add(automatic, 0, wxALIGN_CENTER_VERTICAL | wxRIGHT, 6);
    display->Add(visual, 1, wxALIGN_CENTER_VERTICAL);
    auto* gain = new wxBoxSizer(wxHORIZONTAL);
    gain->Add(new wxStaticText(&dlg, wxID_ANY, _("Gain")), 0, wxALIGN_CENTER_VERTICAL | wxLEFT | wxRIGHT, 4);
    gain->Add(sensitivity);
    display->Add(gain, 0, wxALIGN_CENTER_VERTICAL);
    layout->Add(display, 0, wxEXPAND | wxLEFT | wxRIGHT | wxBOTTOM, 8);
    layout->Add(stats, 0, wxEXPAND | wxLEFT | wxRIGHT, 8);
    layout->Add(note, 0, wxEXPAND | wxLEFT | wxRIGHT, 10);

    auto* buttons = new wxBoxSizer(wxHORIZONTAL);
    auto* preview = new wxButton(&dlg, wxID_ANY, _("Preview"));
    auto* reset = new wxButton(&dlg, wxID_ANY, _("Show Original"));
    auto* create = new wxButton(&dlg, wxID_ANY, _("Create Slider..."));
    preview->SetDefault();
    buttons->Add(preview);
    buttons->Add(reset, 0, wxLEFT, 5);
    buttons->AddStretchSpacer();
    buttons->Add(create, 0, wxLEFT, 10);
    buttons->Add(new wxButton(&dlg, wxID_CANCEL), 0, wxLEFT, 5);
    layout->Add(buttons, 0, wxALL | wxEXPAND, 10);
    dlg.SetSizer(layout);

    // Preview changes only the viewport. Cancel leaves the slider data, masks and redo history alone.
    reset->Disable();
    auto updateHint = [&]() {
        if (!patch->IsChecked())
            hint = _("Uses the current slider values and masks.\nSave the reference with the outfit.");
        else if (affectBody->IsChecked())
            hint = _("The reference recedes where clearance is needed.\nSave the reference with the outfit.");
        else if (!compensate->IsChecked())
            hint = _("The unchanged body may show through the groove.\nEnable compensation or move the original body.");
        else
            hint = _("The patch and moving shapes lift together.\nSave the accessory without the reference.");
        showNote(hint, false);
    };
    auto useCuffs = [&]() { return static_cast<SqueezeArea>(area->GetSelection()) == SqueezeArea::Cuffs; };
    auto usePasses = [&]() { return !useCuffs() && static_cast<SqueezeArea>(area->GetSelection()) != SqueezeArea::Breasts; };
    auto state = std::make_unique<UndoStateProject>();
    SqueezePatch plan;
    auto settings = [&]() {
        std::vector<NiShape*> covers, followers, thin;
        for (unsigned i = 0; i < shapes.size(); i++) {
            if (roles->GetToggleValue(i, PressColumn)) {
                covers.push_back(shapes[i]);
                if (roles->GetToggleValue(i, ThinColumn))
                    thin.push_back(shapes[i]);
            }
            if (roles->GetToggleValue(i, MoveColumn))
                followers.push_back(shapes[i]);
        }
        std::array<float, 11> placement{};
        if (useLattice())
            for (size_t i = 0; i < placement.size(); i++)
                placement[i] = static_cast<float>(cageSpins[i]->GetValue());
        return std::make_tuple(std::move(covers), std::move(followers), static_cast<SqueezeArea>(area->GetSelection()), patch->IsChecked(),
                               depth->GetValue(), width->GetValue(), bulge->GetValue(), bulgeWidth->GetValue(),
                               contact->GetValue(), tent->GetValue(), radius->GetValue(), placement, useLattice() && mirrorX->IsChecked(),
                               patch->IsChecked() && compensate->IsChecked(), patch->IsChecked() && affectBody->IsChecked(),
                               patch->IsChecked() && compensate->IsChecked() ? extraLift->GetValue() : 0.0,
                               patch->IsChecked() && affectBody->IsChecked() ? bodyGap->GetValue() : 0.0,
                               patch->IsChecked() && trimPatch->IsChecked() ? patchCutoff->GetValue() : 0.0,
                               upper->GetValue(), useCuffs() ? 100.0 : lower->GetValue(), std::move(thin), usePasses() ? static_cast<int>(passes->GetValue()) : 0);
    };
    auto last = settings();
    std::optional<OpResult> prepared;

    using PreviewShapes = std::map<std::string, SqueezePreviewShape>;
    PreviewShapes shown;
    SqueezePatchPreview patchPreview;
    const auto displaySettings = glView->gls.GetDisplaySettings();
    // A previous patch can physically cover the new heatmap. Match its
    // inset rest surface once per dialog, independently of active sliders.
    std::optional<std::map<Mesh*, std::vector<bool>>> previousPatches;
    auto showPrevious = [&](bool heat) {
        if (heat && !previousPatches) {
            previousPatches.emplace();
            std::vector<Vector3> rest;
            auto* nif = project->GetWorkNif();
            for (auto* shape : nif->GetShapes()) {
                const auto& name = shape->name.get();
                if (shape == body || name.size() <= 5 || name.compare(name.size() - 5, 5, " Skin") != 0)
                    continue;
                auto* mesh = glView->GetMesh(name);
                const auto slider = name.substr(0, name.size() - 5);
                if (!mesh || !mesh->bVisible || !project->ValidSlider(slider) || !project->GetDiffSet(project->activeSet[slider], shape))
                    continue;
                std::vector<Vector3> surface;
                std::vector<Triangle> tris;
                if (rest.empty())
                    nif->GetVertsForShape(body, rest);
                nif->GetVertsForShape(shape, surface);
                shape->GetTriangles(tris);
                auto& covered = (*previousPatches)[mesh];
                for (const auto& hit : MeshAnalysis::ClosestSurfacePoints(surface, tris, rest, .02f))
                    covered.push_back(hit.triangle >= 0);
            }
        }
        if (!previousPatches)
            return;
        for (const auto& [mesh, covered] : *previousPatches) {
            mesh->bVisible = true;
            if (!heat || shown.count(mesh->shapeName))
                continue;
            if (std::get<3>(last)) {
                mesh->bVisible = !plan.Overlaps(covered);
                continue;
            }
            for (const auto& change : state->usss)
                if (change.shapeName == body->name.get())
                    for (const auto& entry : change.restDiffs)
                        if (covered[entry.first]) {
                            mesh->bVisible = false;
                            break;
                        }
        }
    };
    // Include stationary pressing pieces in clipping checks. Their colors
    // are temporary too, even though they have no entry in the undo state.
    std::vector<SqueezePreviewShape> clipOutfits;
    auto clearClipping = [&]() {
        for (auto& outfit : clipOutfits)
            outfit.RestoreColors();
        clipOutfits.clear();
    };
    auto setVisual = [&](int mode) {
        clearClipping();
        showPrevious(mode != Normal);
        auto view = displaySettings;
        // Wireframe belongs to the user even while preview colors are active.
        view.wireframe = glView->gls.GetDisplaySettings().wireframe;
        auto& skin = patchPreview.skin;
        if (mode == Normal) {
            skin.RestoreColors();
            for (auto& entry : shown)
                entry.second.RestoreColors();
            glView->gls.SetDisplaySettings(view);
            return;
        }
        view.vertexColors = true;
        view.textures = view.tints = view.mask = view.weightColors = false;
        glView->gls.SetDisplaySettings(view);
        const float scale = strength->GetValue() * .01f;
        if (skin.mesh)
            skin.StartColors();
        for (auto& [name, item] : shown) {
            if (mode == Clipping && item.shape != body)
                item.RestoreColors();
            else
                item.StartColors();
        }
        if (mode == Clipping) {
            auto& ref = shown.at(body->name.get());
            for (auto* shape : shapes) {
                auto* mesh = glView->GetMesh(shape->name.get());
                if (!mesh || !mesh->bVisible)
                    continue;
                auto& cloth = clipOutfits.emplace_back();
                cloth.shape = shape;
                cloth.mesh = mesh;
                cloth.StartColors();
                cloth.original.reserve(mesh->nVerts);
                for (int i = 0; i < mesh->nVerts; ++i) {
                    auto pos = ref.mesh->TransformPosModelToMesh(mesh->TransformPosMeshToModel(mesh->verts[i]));
                    cloth.original.push_back(Mesh::TransformPosMeshToNif(pos));
                }
            }
            ShowSqueezeClipping(ref, skin, plan, scale, clipOutfits);
            return;
        }
        const float multiplier = scale * static_cast<float>(sensitivity->GetValue());
        const Vector3 yellow(1, .8f, 0);
        for (const auto& change : state->usss) {
            auto& item = shown.at(change.shapeName);
            const bool patchBody = item.shape == body && std::get<3>(last);
            if (mode == Heatmap) {
                item.ShowHeatmap(change, patchBody ? &plan.pressure : nullptr, multiplier);
                if (patchBody && skin.mesh)
                    skin.ShowHeatmap(change, &plan.heat, multiplier);
            }
            else {
                for (const auto& [i, delta] : patchBody ? plan.bodyDiffs : change.restDiffs)
                    if (!delta.IsZero())
                        item.mesh->vcolors[i] = yellow;
                if (patchBody && skin.mesh)
                    for (size_t i = 0; i < plan.deltas.size(); ++i)
                        if (!plan.deltas[i].IsZero())
                            skin.mesh->vcolors[i] = yellow;
            }
        }
    };
    auto drawCage = [&]() {
        glView->gls.DeleteOverlay("SqueezeLattice");
        if (!useLattice() || !showCage->IsChecked() || cage.grid.dimensions.x <= 0)
            return;
        if (auto* mesh = glView->GetMesh(body->name.get()))
            DrawSqueezeLattice(glView->gls, *mesh, cage);
    };
    auto restore = [&]() {
        timer.Stop();
        reset->Disable();
        if (shown.empty() && !glView->gls.GetOverlay("SqueezeLattice"))
            return;
        glView->gls.DeleteOverlay("SqueezeLattice");
        setVisual(Normal);
        patchPreview.Clear(glView->gls);
        for (auto& [name, item] : shown)
            glView->UpdateMeshVertices(name, &item.original, false, true, false);
        shown.clear();
        glView->Render();
    };

    auto showStatus = [&]() {
        showNote(prepared && !prepared->ok ? wxString::FromUTF8(prepared->error) : hint);
        if (prepared && prepared->ok && std::get<3>(last))
            stats->SetLabel(wxString::Format(_("Patch: %zu vertices, %zu triangles"), plan.positions.size(), plan.triangles.size()));
        else
            stats->SetLabel(wxEmptyString);
    };
    // The same solution can be shown again or committed until its inputs change.
    auto prepare = [&](bool autoUpdate) {
        timer.Stop();
        auto next = settings();
        const bool unchanged = next == last;
        if (unchanged && (autoUpdate || !shown.empty())) {
            showStatus();
            return false;
        }
        if (!prepared || !unchanged) {
            last = std::move(next);
            const auto& [covers, followers, mode, makePatch, d, w, b, bw, dist, gap, smoothing, placement, mirrored,
                         liftPatch, moveBody, lift, gapUnderPatch, cutoff, upperPercent, lowerPercent, thin, iterations] = last;
            if (mode == SqueezeArea::Lattice) {
                cage.mirrorX = mirrored;
                cage.expansion = placement[0];
                cage.falloff = placement[1];
                for (int i = 0; i < 3; i++) {
                    cage.offset[i] = placement[2 + i];
                    cage.degrees[i] = placement[5 + i];
                    cage.scale[i] = placement[8 + i];
                }
            }
            options.compensatePatch = liftPatch;
            options.affectBody = moveBody;
            options.extraLift = static_cast<float>(lift);
            options.bodyGap = static_cast<float>(gapUnderPatch);
            options.patchCutoff = static_cast<float>(cutoff);
            options.smoothing = iterations;
            options.depth = static_cast<float>(d);
            options.depthWidth = static_cast<float>(w);
            options.bulge = static_cast<float>(b);
            options.upperBulge = static_cast<float>(upperPercent / 100);
            options.lowerBulge = static_cast<float>(lowerPercent / 100);
            options.bulgeWidth = static_cast<float>(bw);
            options.contactDistance = static_cast<float>(dist);
            options.tentDistance = static_cast<float>(gap);
            ProjectOperations ops(*project, editor);
            prepared = ops.PrepareSqueeze(covers, followers, options, static_cast<float>(smoothing), *state, mode, makePatch ? &plan : nullptr, &cage, thin);
        }
        showStatus();
        if (!prepared->ok) {
            restore();
            if (useLattice() && cage.grid.dimensions.x > 0) {
                drawCage();
                glView->Render();
                reset->Enable();
            }
            if (!autoUpdate)
                wxMessageBox(message, _("Squeeze"), wxOK | wxICON_WARNING, &dlg);
        }
        return prepared->ok;
    };
    auto displayPreview = [&](bool scaleOnly = false) {
        clearClipping();
        const float scale = strength->GetValue() * .01f;
        if (!scaleOnly)
            patchPreview.Clear(glView->gls);
        PreviewShapes previous;
        previous.swap(shown);
        for (const auto& change : state->usss) {
            const auto& name = change.shapeName;
            if (auto existing = previous.extract(name))
                shown.insert(std::move(existing));
            auto& item = shown[name];
            if (!item.shape) {
                item.shape = project->GetWorkNif()->FindBlockByName<NiShape>(name);
                item.mesh = glView->GetMesh(name);
                project->GetMorphedVerts(item.shape, item.original);
            }
            auto verts = item.original;
            const bool showBody = item.shape == body && previewBody->IsChecked() && options.affectBody;
            if (item.shape == body && std::get<3>(last) && !showBody) {
                if (auto* mesh = patchPreview.skin.mesh) {
                    for (int i = 0; i < mesh->nVerts; ++i)
                        mesh->verts[i] = Mesh::TransformPosNifToMesh(plan.positions[i] + plan.deltas[i] * scale);
                    mesh->QueueUpdate(Mesh::UpdateType::Position);
                    mesh->SmoothNormals();
                    continue;
                }
                item.RestoreColors();
                patchPreview.Show(glView->gls, *item.mesh, plan, scale);
            }
            else {
                for (const auto& diff : showBody ? plan.bodyDiffs : change.restDiffs)
                    verts[diff.first] += diff.second * scale;
            }
            glView->UpdateMeshVertices(name, &verts, false, true, false);
        }
        // A follower may have been unchecked or lost contact.
        for (auto& [name, item] : previous) {
            item.RestoreColors();
            glView->UpdateMeshVertices(name, &item.original, false, true, false);
        }
        if (visual->GetSelection() != Normal)
            setVisual(visual->GetSelection());
        if (!scaleOnly)
            drawCage();
        glView->Render();
        reset->Enable();
    };
    auto showPreview = [&](bool autoUpdate) {
        if (prepare(autoUpdate))
            displayPreview();
    };
    previewBody->Bind(wxEVT_CHECKBOX, [&](wxCommandEvent&) {
        if (!shown.empty())
            displayPreview();
    });
    // Typing and spinning can both report the same edit. Wait for a short
    // pause, then compare the actual settings before starting a solve.
    auto changed = [&](wxCommandEvent&) { schedule(); };
    for (auto& [key, spin] : spins) {
        spin->Bind(wxEVT_TEXT, changed);
        spin->Bind(wxEVT_SPINCTRLDOUBLE, changed);
    }
    mirrorX->Bind(wxEVT_CHECKBOX, changed);
    roles->Bind(wxEVT_DATAVIEW_ITEM_VALUE_CHANGED, changed);
    roles->Bind(wxEVT_DATAVIEW_COLUMN_HEADER_CLICK, [&](wxDataViewEvent& event) {
        auto* headerColumn = event.GetDataViewColumn();
        const int column = headerColumn ? static_cast<int>(headerColumn->GetModelColumn()) : event.GetColumn();
        if (column < PressColumn || column > ThinColumn)
            return;
        bool all = true;
        for (unsigned i = 0; i < shapes.size(); ++i)
            all &= roles->GetToggleValue(i, column);
        for (unsigned i = 0; i < shapes.size(); ++i)
            roles->SetToggleValue(!all, i, column);
        schedule();
    });
    auto updateControls = [&]() {
        lower->Enable(!useCuffs());
        passes->Enable(usePasses());
        extraLift->Enable(compensate->IsChecked());
        bodyGap->Enable(affectBody->IsChecked());
        patchCutoff->Enable(trimPatch->IsChecked());
        const bool showBody = patch->IsChecked() && affectBody->IsChecked();
        previewBody->Enable(showBody);
        if (!showBody)
            previewBody->SetValue(false);
        controls->Show(cageFields, useLattice());
        controls->Show(patchFields, patch->IsChecked());
        layout->Show(stats, patch->IsChecked());
        updateHint();
        fitDialog();
    };
    auto modeChanged = [&](wxCommandEvent&) {
        if (!automatic->IsChecked() || showCage->IsShown() != useLattice())
            restore();
        updateControls();
        schedule();
    };
    area->Bind(wxEVT_CHOICE, modeChanged);
    compensate->Bind(wxEVT_CHECKBOX, modeChanged);
    affectBody->Bind(wxEVT_CHECKBOX, modeChanged);
    trimPatch->Bind(wxEVT_CHECKBOX, modeChanged);
    patch->Bind(wxEVT_CHECKBOX, modeChanged);
    showCage->Bind(wxEVT_CHECKBOX, [&](wxCommandEvent&) {
        if (reset->IsEnabled()) {
            drawCage();
            glView->Render();
        }
    });
    automatic->Bind(wxEVT_CHECKBOX, [&](wxCommandEvent&) { timer.Stop(); });
    dlg.Bind(wxEVT_TIMER, [&](wxTimerEvent&) {
        if (!automatic->IsChecked())
            return;
        for (auto& [key, spin] : spins) {
            if (!spin->IsShown() || !spin->IsEnabled())
                continue;
            double value;
            if (!spin->GetTextValue().ToDouble(&value) || !std::isfinite(value) || value < spin->GetMin() || value > spin->GetMax())
                return;
        }
        showPreview(true);
    }, timer.GetId());
    auto redrawColors = [&]() {
        if (!shown.empty()) {
            setVisual(visual->GetSelection());
            glView->Render();
        }
    };
    visual->Bind(wxEVT_CHOICE, [&](wxCommandEvent&) {
        display->Show(gain, visual->GetSelection() == Heatmap);
        dlg.Layout();
        redrawColors();
    });
    double previousGain = sensitivity->GetValue();
    auto changeGain = [&](wxCommandEvent&) {
        if (previousGain != sensitivity->GetValue()) {
            previousGain = sensitivity->GetValue();
            redrawColors();
        }
    };
    sensitivity->Bind(wxEVT_TEXT, changeGain);
    sensitivity->Bind(wxEVT_SPINCTRLDOUBLE, changeGain);
    resetButton(&dlg, gain, _("heatmap sensitivity"), [&]() {
        previousGain = 1;
        sensitivity->SetValue(1);
        redrawColors();
    });
    display->Hide(gain);
    int lastStrength = strength->GetValue();
    auto scrub = [&]() {
        if (lastStrength == strength->GetValue())
            return;
        lastStrength = strength->GetValue();
        percent->SetLabel(wxString::Format("%d%%", lastStrength));
        if (!shown.empty())
            displayPreview(true);
    };
    strength->Bind(wxEVT_SLIDER, [&](wxCommandEvent&) { scrub(); });
    resetButton(&dlg, strengthRow, _("preview strength"), [&]() {
        strength->SetValue(100);
        scrub();
    });

    // Share one format for the last settings and portable presets. Shape
    // roles and masks belong to this project, preview switches to this session.
    const std::map<std::string, wxCheckBox*> flags{{"patch", patch}, {"compensate", compensate}, {"affectBody", affectBody},
                                                  {"trimPatch", trimPatch}, {"mirrorX", mirrorX}, {"showCage", showCage}};
    auto encode = [&]() {
        nlohmann::json data{{"squeeze", 1}, {"area", area->GetSelection()}, {"gain", sensitivity->GetValue()}};
        for (const auto& [key, spin] : spins)
            data[key] = spin->GetValue();
        for (const auto& [key, flag] : flags)
            data[key] = flag->IsChecked();
        return data.dump();
    };
    auto decode = [&](const std::string& text) {
        auto data = nlohmann::json::parse(text, nullptr, false);
        if (!data.is_object() || !data.contains("squeeze") || data.at("squeeze") != 1 || !data.contains("area")
            || !data.at("area").is_number_unsigned() || data.at("area") >= area->GetCount())
            return false;
        // Older presets predate trimming and keep their full patch.
        if (!data.contains("trimPatch") && !data.contains("patchCutoff")) {
            data["trimPatch"] = false;
            data["patchCutoff"] = defaultCutoff;
        }
        auto valid = [&](const std::string& key, wxSpinCtrlDouble* spin) {
            if (!data.contains(key) || !data.at(key).is_number())
                return false;
            const double value = data.at(key).get<double>();
            return value >= spin->GetMin() && value <= spin->GetMax() && (spin->GetDigits() || value == std::floor(value));
        };
        if (!valid("gain", sensitivity))
            return false;
        for (const auto& [key, spin] : spins)
            if (!valid(key, spin))
                return false;
        for (const auto& [key, flag] : flags)
            if (!data.contains(key) || !data.at(key).is_boolean())
                return false;
        area->SetSelection(data.at("area").get<int>());
        for (const auto& [key, spin] : spins)
            spin->SetValue(data.at(key).get<double>());
        for (const auto& [key, flag] : flags)
            flag->SetValue(data.at(key).get<bool>());
        sensitivity->SetValue(data.at("gain").get<double>());
        return true;
    };
    const auto defaults = encode();
    const auto presetFilter = _("Squeeze presets (*.squeeze)|*.squeeze");
    save->Bind(wxEVT_BUTTON, [&](wxCommandEvent&) {
        wxFileDialog file(&dlg, _("Save Squeeze preset"), wxString::FromUTF8(ProjectUtil::GetToolPresetPath()), "", presetFilter, wxFD_SAVE | wxFD_OVERWRITE_PROMPT);
        if (file.ShowModal() != wxID_OK)
            return;
        const auto data = encode();
        wxTempFile output(file.GetPath());
        if (!output.IsOpened() || !output.Write(data.data(), data.size()) || !output.Commit())
            wxMessageBox(_("Could not save the Squeeze preset."), _("Squeeze"), wxOK | wxICON_ERROR, &dlg);
    });
    auto applyPreset = [&](const std::string& data) {
        if (!decode(data)) {
            wxMessageBox(_("Invalid Squeeze preset. Settings unchanged."), _("Squeeze"), wxOK | wxICON_WARNING, &dlg);
            return;
        }
        previousGain = sensitivity->GetValue();
        const bool same = settings() == last;
        if (!same)
            restore();
        updateControls();
        if (!same)
            schedule();
        else if (!shown.empty()) {
            drawCage();
            redrawColors();
        }
    };
    load->Bind(wxEVT_BUTTON, [&](wxCommandEvent&) {
        wxFileDialog file(&dlg, _("Load Squeeze preset"), wxString::FromUTF8(ProjectUtil::GetToolPresetPath()), "", presetFilter, wxFD_OPEN | wxFD_FILE_MUST_EXIST);
        if (file.ShowModal() != wxID_OK)
            return;
        wxFile input(file.GetPath());
        const auto size = input.IsOpened() ? input.Length() : -1;
        std::string data(size > 0 && size <= 65536 ? static_cast<size_t>(size) : 0, '\0');
        if (data.empty() || input.Read(data.data(), data.size()) != size) {
            wxMessageBox(_("Could not read the Squeeze preset."), _("Squeeze"), wxOK | wxICON_ERROR, &dlg);
            return;
        }
        applyPreset(data);
    });
    resetButton(&dlg, header, _("all settings"), [&]() { applyPreset(defaults); });
    decode(OutfitStudioConfig["SqueezeSettings"]);
    previousGain = sensitivity->GetValue();
    last = settings();
    updateControls();
    dlg.CenterOnParent();
    preview->Bind(wxEVT_BUTTON, [&](wxCommandEvent&) { showPreview(false); });
    reset->Bind(wxEVT_BUTTON, [&](wxCommandEvent&) {
        restore();
        stats->SetLabel(wxEmptyString);
        showNote(hint);
    });
    wxGUIEventLoop loop;
    create->Bind(wxEVT_BUTTON, [&](wxCommandEvent&) {
        restore();
        if (!prepare(false))
            return;
        if (patch->IsChecked()) {
            std::string suggested = "Squeeze";
            for (int n = 2; project->ValidSlider(suggested) || project->IsValidShape(suggested + " Skin"); n++)
                suggested = "Squeeze " + std::to_string(n);
            const auto prompt = _("Name the new slider. Its skin patch will use the same name followed by ' Skin'.");
            const std::string name{GetTextFromUser(prompt, _("Generate Skin Patch"), wxString::FromUTF8(suggested), &dlg).ToUTF8()};
            if (name.empty())
                return;
            const auto& covers = std::get<0>(last);
            auto result = ProjectOperations(*project, editor).CreateSqueezePatch(*state, plan, name, covers);
            if (!result.ok) {
                wxMessageBox(wxString::FromUTF8(result.error), _("Squeeze"), wxOK | wxICON_WARNING, &dlg);
                return;
            }
        }
        loop.ScheduleExit(wxID_OK);
    });
    const int result = RunSqueezeDialog(dlg, *glView, loop);
    OutfitStudioConfig.SetValue("SqueezeSettings", encode());
    if (result != wxID_OK || (state->usss.empty() && state->deletedShapes.empty())) {
        restore();
        return;
    }

    if (state->undoType == UndoType::SqueezePatch) {
        editor.undoHistory.PushState(std::move(state));
        ApplyRefresh(RefreshFlags::ShapeList | RefreshFlags::SliderSet | RefreshFlags::Meshes | RefreshFlags::PendingChanges);
        return;
    }
    state->sliderName = NewSlider("Squeeze");
    if (state->sliderName.empty())
        return;
    EnterSliderEdit(state->sliderName);
    ScrollToActiveSlider();
    glView->ApplyUndoState(editor.undoHistory.PushState(std::move(state)), false);
    UpdateUndoTools();
}

void OutfitStudioFrame::OnSliderFixClipping(wxCommandEvent& WXUNUSED(event)) {
	if (!editor.bEditSlider) {
		wxMessageBox(_("You must be in slider edit mode to fix clipping for a slider."), _("Fix Clipping"), wxICON_WARNING);
		return;
	}

	NiShape* refShape = project->GetBaseShape();
	if (!refShape) {
		wxMessageBox(_("No reference shape set."), _("Fix Clipping"), wxICON_WARNING);
		return;
	}

	float strength = 0.0f;
	if (!ShowClippingFixStrength(strength))
		return;

	ClippingFixOptions options;
	options.strength = strength;
	options.fixPokeThrough = true;

	UndoStateProject* usp = glView->GetUndoHistory()->PushState();
	usp->undoType = UndoType::VertexPosition;

	float sliderscale = project->SliderValue(editor.activeSlider);
	if (sliderscale == 0.0)
		sliderscale = 1.0;

	for (auto& sel : selectedItems) {
		NiShape* shape = sel->GetShape();
		if (project->IsBaseShape(shape))
			continue;

		if (!ClippingFixer::IsEligibleForFix(*project->GetWorkNif(), shape))
			continue;

		// Only process shapes that have a diff for the active slider
		size_t sliderIndex = 0;
		if (!project->SliderIndexFromName(editor.activeSlider, sliderIndex))
			continue;

		TargetDataDiffs* diffSet = project->GetDiffSet(project->activeSet[sliderIndex], shape);
		if (!diffSet || diffSet->empty())
			continue;

		// Masked vertices keep their place, a soft mask border blends into the fix
		std::vector<float> fixWeights = MaskOps::FixWeights(glView->GetMesh(shape->name.get()));
		std::unordered_set<uint16_t> allowed;
		for (size_t i = 0; i < fixWeights.size(); i++)
			if (fixWeights[i] > 0.0f)
				allowed.insert(static_cast<uint16_t>(i));

		if (!fixWeights.empty() && allowed.empty())
			continue;

		TargetDataDiffs morphDiffs;
		project->CalcSliderClippingCorrection(shape, editor.activeSlider, options.strength, morphDiffs, fixWeights.empty() ? nullptr : &allowed);
		for (auto& diff : morphDiffs)
			if (diff.first < fixWeights.size())
				diff.second *= fixWeights[diff.first];

		if (morphDiffs.empty())
			continue;

		std::vector<Vector3> outfitVerts;
		project->GetLiveVerts(shape, outfitVerts);

		UndoStateShape uss;
		uss.shapeName = shape->name.get();

		for (auto& diffEntry : morphDiffs) {
			uint16_t vertIndex = diffEntry.first;
			if (vertIndex >= outfitVerts.size())
				continue;

			Vector3 start = Mesh::TransformPosNifToMesh(outfitVerts[vertIndex]);
			uss.pointStartState[vertIndex] = start;
			uss.pointEndState[vertIndex] = start + diffEntry.second * sliderscale;
		}

		if (!uss.pointStartState.empty())
			usp->usss.push_back(std::move(uss));
	}

	if (usp->usss.empty()) {
		glView->GetUndoHistory()->PopState();
		return;
	}

	usp->sliderName = editor.activeSlider;
	usp->sliderscale = sliderscale;

	glView->ApplyUndoState(usp, false);

	if (glView->GetTransformMode())
		glView->ShowTransformTool();

	UpdateUndoTools();
	HighlightSliderData();
}

void OutfitStudioFrame::OnSliderConform(wxCommandEvent& WXUNUSED(event)) {
	if (!project->GetBaseShape())
		return;

	std::vector<NiShape*> shapes;
	for (auto& i : selectedItems)
		shapes.push_back(i->GetShape());

	ConformShapes(shapes);
}

void OutfitStudioFrame::OnSliderConformAll(wxCommandEvent& WXUNUSED(event)) {
	if (!project->GetBaseShape())
		return;

	auto shapes = project->GetWorkNif()->GetShapes();
	ConformShapes(shapes);
}

int OutfitStudioFrame::ConformShapes(std::vector<NiShape*> shapes, bool silent) {
	if (shapes.empty())
		return 0;

	StartProgress(_("Conforming shapes..."));

	ConformOptions options;
	if (ShowConform(options, silent)) {
		wxLogMessage("Conforming shapes...");

		// Collect shown slider names before zeroing
		for (size_t i = 0; i < project->SliderCount(); i++)
			if (project->SliderShow(i))
				options.sliderNames.push_back(project->GetSliderName(i));

		std::vector<NiShape*> targetShapes;
		for (auto* shape : shapes)
			if (shape && !project->IsBaseShape(shape))
				targetShapes.push_back(shape);

		std::vector<std::string> conformSliderNames;
		project->GetConformSliderNames(options, conformSliderNames);
		if (!ConfirmSliderDataLocalForEdit(targetShapes, conformSliderNames)) {
			EndProgress();
			HighlightSliderData();
			return 0;
		}

		OpResult result = ProjectOperations(*project, editor).ConformSliders(shapes, options);
		ApplyRefresh(result.refresh);

		if (statusBar)
			statusBar->SetStatusText(_("All shapes conformed."));

		wxLogMessage("All shapes conformed.");
	}

	EndProgress();
	HighlightSliderData();
	return 0;
}

bool OutfitStudioFrame::ShowConform(ConformOptions& options, bool silent) {
	CloseBrushSettings();

	wxDialog dlg;
	if (wxXmlResource::Get()->LoadDialog(&dlg, this, "dlgConforming")) {
		XRCCTRL(dlg, "proximityRadiusSlider", wxSlider)->Bind(wxEVT_SLIDER, [&dlg](wxCommandEvent&) {
			float changed = XRCCTRL(dlg, "proximityRadiusSlider", wxSlider)->GetValue() / 1000.0f;
			XRCCTRL(dlg, "proximityRadiusText", wxTextCtrl)->ChangeValue(wxString::Format("%0.5f", changed));
		});

		XRCCTRL(dlg, "proximityRadiusText", wxTextCtrl)->Bind(wxEVT_TEXT, [&dlg](wxCommandEvent&) {
			float changed = atof(XRCCTRL(dlg, "proximityRadiusText", wxTextCtrl)->GetValue().c_str());
			XRCCTRL(dlg, "proximityRadiusSlider", wxSlider)->SetValue(changed * 1000);
		});

		XRCCTRL(dlg, "maxResultsSlider", wxSlider)->Bind(wxEVT_SLIDER, [&dlg](wxCommandEvent&) {
			int changed = XRCCTRL(dlg, "maxResultsSlider", wxSlider)->GetValue();
			XRCCTRL(dlg, "maxResultsText", wxTextCtrl)->ChangeValue(wxString::Format("%d", changed));
		});

		XRCCTRL(dlg, "noTargetLimit", wxCheckBox)->Bind(wxEVT_CHECKBOX, [&dlg](wxCommandEvent&) {
			bool noTargetLimit = XRCCTRL(dlg, "noTargetLimit", wxCheckBox)->IsChecked();
			XRCCTRL(dlg, "maxResultsText", wxTextCtrl)->Enable(!noTargetLimit);
			XRCCTRL(dlg, "maxResultsSlider", wxSlider)->Enable(!noTargetLimit);

			if (noTargetLimit) {
				XRCCTRL(dlg, "proximityRadiusText", wxTextCtrl)->ChangeValue("5.00000");
				XRCCTRL(dlg, "proximityRadiusSlider", wxSlider)->SetValue(5000);
			}
		});

		auto updateSmoothingState = [&dlg]() {
			bool smoothResults = XRCCTRL(dlg, "smoothResults", wxCheckBox)->IsChecked();
			XRCCTRL(dlg, "smoothIterationsText", wxTextCtrl)->Enable(smoothResults);
			XRCCTRL(dlg, "smoothStrengthText", wxTextCtrl)->Enable(smoothResults);
		};

		XRCCTRL(dlg, "smoothResults", wxCheckBox)->Bind(wxEVT_CHECKBOX, [&updateSmoothingState](wxCommandEvent&) {
			updateSmoothingState();
		});
		updateSmoothingState();

		auto updateFixClippingState = [&dlg]() {
			bool fixClipping = XRCCTRL(dlg, "fixClipping", wxCheckBox)->IsChecked();
			XRCCTRL(dlg, "fixClippingStrengthText", wxTextCtrl)->Enable(fixClipping);
		};

		XRCCTRL(dlg, "fixClipping", wxCheckBox)->Bind(wxEVT_CHECKBOX, [&updateFixClippingState](wxCommandEvent&) {
			updateFixClippingState();
		});
		updateFixClippingState();

		XRCCTRL(dlg, "presetDefault", wxButton)->Bind(wxEVT_BUTTON, [&dlg](wxCommandEvent&) {
			XRCCTRL(dlg, "noTargetLimit", wxCheckBox)->SetValue(false);
			XRCCTRL(dlg, "smoothResults", wxCheckBox)->SetValue(false);
			XRCCTRL(dlg, "smoothIterationsText", wxTextCtrl)->Disable();
			XRCCTRL(dlg, "smoothStrengthText", wxTextCtrl)->Disable();
			XRCCTRL(dlg, "fixClipping", wxCheckBox)->SetValue(false);
			XRCCTRL(dlg, "fixClippingStrengthText", wxTextCtrl)->ChangeValue("50");
			XRCCTRL(dlg, "fixClippingStrengthText", wxTextCtrl)->Disable();
			XRCCTRL(dlg, "noSqueeze", wxCheckBox)->SetValue(false);
			XRCCTRL(dlg, "solidMode", wxCheckBox)->SetValue(false);
			XRCCTRL(dlg, "proximityRadiusText", wxTextCtrl)->ChangeValue("10.00000");
			XRCCTRL(dlg, "proximityRadiusSlider", wxSlider)->SetValue(10000);
			XRCCTRL(dlg, "maxResultsText", wxTextCtrl)->Enable();
			XRCCTRL(dlg, "maxResultsSlider", wxSlider)->Enable();
			XRCCTRL(dlg, "maxResultsText", wxTextCtrl)->ChangeValue("10");
			XRCCTRL(dlg, "maxResultsSlider", wxSlider)->SetValue(10);
		});

		XRCCTRL(dlg, "presetEvenMovement", wxButton)->Bind(wxEVT_BUTTON, [&dlg](wxCommandEvent&) {
			XRCCTRL(dlg, "noTargetLimit", wxCheckBox)->SetValue(true);
			XRCCTRL(dlg, "smoothResults", wxCheckBox)->SetValue(false);
			XRCCTRL(dlg, "smoothIterationsText", wxTextCtrl)->Disable();
			XRCCTRL(dlg, "smoothStrengthText", wxTextCtrl)->Disable();
			XRCCTRL(dlg, "fixClipping", wxCheckBox)->SetValue(false);
			XRCCTRL(dlg, "fixClippingStrengthText", wxTextCtrl)->ChangeValue("50");
			XRCCTRL(dlg, "fixClippingStrengthText", wxTextCtrl)->Disable();
			XRCCTRL(dlg, "noSqueeze", wxCheckBox)->SetValue(true);
			XRCCTRL(dlg, "solidMode", wxCheckBox)->SetValue(false);
			XRCCTRL(dlg, "maxResultsText", wxTextCtrl)->Disable();
			XRCCTRL(dlg, "maxResultsSlider", wxSlider)->Disable();
			XRCCTRL(dlg, "proximityRadiusText", wxTextCtrl)->ChangeValue("5.00000");
			XRCCTRL(dlg, "proximityRadiusSlider", wxSlider)->SetValue(5000);
		});

		XRCCTRL(dlg, "presetSmoothClipping", wxButton)->Bind(wxEVT_BUTTON, [&dlg](wxCommandEvent&) {
			XRCCTRL(dlg, "noTargetLimit", wxCheckBox)->SetValue(true);
			XRCCTRL(dlg, "smoothResults", wxCheckBox)->SetValue(true);
			XRCCTRL(dlg, "smoothIterationsText", wxTextCtrl)->Enable();
			XRCCTRL(dlg, "smoothStrengthText", wxTextCtrl)->Enable();
			XRCCTRL(dlg, "fixClipping", wxCheckBox)->SetValue(true);
			XRCCTRL(dlg, "fixClippingStrengthText", wxTextCtrl)->ChangeValue("50");
			XRCCTRL(dlg, "fixClippingStrengthText", wxTextCtrl)->Enable();
			XRCCTRL(dlg, "noSqueeze", wxCheckBox)->SetValue(true);
			XRCCTRL(dlg, "solidMode", wxCheckBox)->SetValue(false);
			XRCCTRL(dlg, "maxResultsText", wxTextCtrl)->Disable();
			XRCCTRL(dlg, "maxResultsSlider", wxSlider)->Disable();
			XRCCTRL(dlg, "proximityRadiusText", wxTextCtrl)->ChangeValue("5.00000");
			XRCCTRL(dlg, "proximityRadiusSlider", wxSlider)->SetValue(5000);
		});

		XRCCTRL(dlg, "presetSolidObject", wxButton)->Bind(wxEVT_BUTTON, [&dlg](wxCommandEvent&) {
			XRCCTRL(dlg, "noTargetLimit", wxCheckBox)->SetValue(true);
			XRCCTRL(dlg, "smoothResults", wxCheckBox)->SetValue(false);
			XRCCTRL(dlg, "smoothIterationsText", wxTextCtrl)->Disable();
			XRCCTRL(dlg, "smoothStrengthText", wxTextCtrl)->Disable();
			XRCCTRL(dlg, "fixClipping", wxCheckBox)->SetValue(false);
			XRCCTRL(dlg, "fixClippingStrengthText", wxTextCtrl)->ChangeValue("50");
			XRCCTRL(dlg, "fixClippingStrengthText", wxTextCtrl)->Disable();
			XRCCTRL(dlg, "noSqueeze", wxCheckBox)->SetValue(false);
			XRCCTRL(dlg, "solidMode", wxCheckBox)->SetValue(true);
			XRCCTRL(dlg, "maxResultsText", wxTextCtrl)->Disable();
			XRCCTRL(dlg, "maxResultsSlider", wxSlider)->Disable();
			XRCCTRL(dlg, "proximityRadiusText", wxTextCtrl)->ChangeValue("10.00000");
			XRCCTRL(dlg, "proximityRadiusSlider", wxSlider)->SetValue(10000);
		});

		dlg.Bind(wxEVT_CHAR_HOOK, &OutfitStudioFrame::OnEnterClose, this);

		if (silent || dlg.ShowModal() == wxID_OK) {
			options.proximityRadius = atof(XRCCTRL(dlg, "proximityRadiusText", wxTextCtrl)->GetValue().c_str());

			bool noTargetLimit = XRCCTRL(dlg, "noTargetLimit", wxCheckBox)->IsChecked();
			if (!noTargetLimit)
				options.maxResults = atol(XRCCTRL(dlg, "maxResultsText", wxTextCtrl)->GetValue().c_str());
			else
				options.maxResults = std::numeric_limits<int>::max();

			options.smoothResultDeltas = XRCCTRL(dlg, "smoothResults", wxCheckBox)->IsChecked();
			options.smoothIterations = atol(XRCCTRL(dlg, "smoothIterationsText", wxTextCtrl)->GetValue().c_str());
			options.smoothStrength = atof(XRCCTRL(dlg, "smoothStrengthText", wxTextCtrl)->GetValue().c_str());
			options.noSqueeze = XRCCTRL(dlg, "noSqueeze", wxCheckBox)->IsChecked();
			options.solidMode = XRCCTRL(dlg, "solidMode", wxCheckBox)->IsChecked();
			options.axisX = XRCCTRL(dlg, "axisX", wxCheckBox)->IsChecked();
			options.axisY = XRCCTRL(dlg, "axisY", wxCheckBox)->IsChecked();
			options.axisZ = XRCCTRL(dlg, "axisZ", wxCheckBox)->IsChecked();
			options.fixClipping = XRCCTRL(dlg, "fixClipping", wxCheckBox)->IsChecked();
			options.fixClippingStrength = std::max(0.0f, std::min(1.0f, static_cast<float>(atof(XRCCTRL(dlg, "fixClippingStrengthText", wxTextCtrl)->GetValue().c_str()) / 100.0f)));
			return true;
		}
	}

	return false;
}

void OutfitStudioFrame::OnFixClippingShape(wxCommandEvent& event) {
	if (editor.bEditSlider) {
		OnSliderFixClipping(event);
		return;
	}

	CloseBrushSettings();

	if (!ShapeSelectionCheck())
		return;

	if (!CheckEditableState())
		return;

	NiShape* refShape = project->GetBaseShape();
	if (!refShape) {
		wxMessageBox(_("No reference shape set."), _("Fix Clipping"), wxICON_WARNING);
		return;
	}

	float strength = 0.0f;
	if (!ShowClippingFixStrength(strength))
		return;

	ClippingFixOptions options;
	options.strength = strength;
	options.fixPokeThrough = true;

	// Get reference shape geometry (unmorphed)
	std::vector<Vector3> bodyVerts;
	std::vector<Triangle> bodyTris;
	project->GetWorkNif()->GetVertsForShape(refShape, bodyVerts);
	refShape->GetTriangles(bodyTris);

	UndoStateProject* usp = glView->GetUndoHistory()->PushState();
	usp->undoType = UndoType::VertexPosition;

	for (auto& sel : selectedItems) {
		NiShape* shape = sel->GetShape();
		if (project->IsBaseShape(shape))
			continue;

		if (!ClippingFixer::IsEligibleForFix(*project->GetWorkNif(), shape))
			continue;

		std::vector<Vector3> outfitVerts;
		project->GetWorkNif()->GetVertsForShape(shape, outfitVerts);

		FixClippingForShape(bodyVerts, bodyTris, shape, outfitVerts, options, usp, MaskOps::FixWeights(glView->GetMesh(shape->name.get())));
	}

	if (usp->usss.empty()) {
		glView->GetUndoHistory()->PopState();
		return;
	}

	glView->ApplyUndoState(usp, false);

	if (glView->GetTransformMode())
		glView->ShowTransformTool();

	UpdateUndoTools();
}
