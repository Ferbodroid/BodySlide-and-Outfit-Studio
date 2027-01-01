/*
BodySlide and Outfit Studio
See the included LICENSE file
*/

// Outfit Studio window: conforming sliders and fixing clipping

#include "OutfitStudioFrame.h"
#include "ShapeTreeItems.h"
#include "FrameHelpers.h"
#include "GLPanel.h"
#include "components/UndoHistory.h"
#include "components/MaskOps.h"
#include "files/HkxFile.h"
#include "components/ClippingFixer.h"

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
// The slider pose stays fixed while the modal dialog is open. Keep the original
// positions and only compute normals if the heatmap is requested.
struct SqueezePreviewShape {
    NiShape* shape = nullptr;
    Mesh* mesh = nullptr;
    std::vector<Vector3> original, normals;
    std::unique_ptr<Vector3[]> savedColors;
    bool savedOverride = false, savedAlpha = false;

    void ShowHeatmap(const UndoStateShape& change, const std::vector<float>* pressure) {
        if (!mesh->vcolors)
            return;
        if (!pressure && normals.empty()) {
            std::vector<Triangle> tris;
            shape->GetTriangles(tris);
            normals = ClippingFixer::OutwardVertexNormals(original, tris);
        }
        if (!savedColors) {
            savedColors = std::move(mesh->vcolors);
            savedOverride = mesh->overrideVertexColors;
            savedAlpha = mesh->vertexAlpha;
            mesh->vcolors = std::make_unique<Vector3[]>(mesh->nVerts);
            mesh->overrideVertexColors = true;
            mesh->vertexAlpha = false;
        }
        const Vector3 gray(0.5f, 0.5f, 0.5f);
        mesh->ColorFill(gray);
        auto paint = [&](size_t i, float distance) {
            const Vector3 color = distance < 0 ? Vector3(1, 0, 0) : Vector3(0, 1, 0);
            mesh->vcolors[i] = gray + (color - gray) * std::sqrt(std::min(1.0f, std::abs(distance)));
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
        if (!savedColors)
            return;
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

    void Show(GLSurface& view, Mesh& body, const SqueezePatch& plan) {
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
            m->verts[i] = Mesh::TransformPosNifToMesh(plan.positions[i] + plan.deltas[i]);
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

    wxDialog dlg(this, wxID_ANY, _("Squeeze"), wxDefaultPosition, wxDefaultSize, wxDEFAULT_DIALOG_STYLE | wxRESIZE_BORDER);
    auto* layout = new wxBoxSizer(wxVERTICAL);
    layout->Add(new wxStaticText(&dlg, wxID_ANY, wxString::Format(_("Reference: %s"), wxString::FromUTF8(body->name.get()))), 0, wxALL, 10);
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
    roles->SetToolTip(_("Press applies pressure to the reference. Move follows the reference. "
                        "Use Thin straps with Press to strengthen narrow contact. Masks limit the affected area."));
    for (auto* shape : shapes)
        roles->AppendItem({wxVariant(wxString::FromUTF8(shape->name.get())), wxVariant(true), wxVariant(true), wxVariant(false)});
    layout->Add(roles, 1, wxEXPAND | wxLEFT | wxRIGHT, 10);

    MeshDeform::ContactMorphOptions options;
    auto* fields = new wxFlexGridSizer(2, 5, 10);
    fields->AddGrowableCol(1);
    fields->Add(new wxStaticText(&dlg, wxID_ANY, _("Pressure area")), 0, wxALIGN_CENTER_VERTICAL);
    auto* area = new wxChoice(&dlg, wxID_ANY);
    area->Append(_("Whole surface"));
    area->Append(_("Open edges"));
    area->Append(_("Unmasked area"));
    area->Append(_("Automatic cuffs"));
    area->Append(_("Automatic breasts"));
    area->Append(_("Lattice"));
    area->SetSelection(0);
    area->SetToolTip(_("Masks apply per vertex in every mode. Unpainted shapes remain available. "
                       "Whole surface uses fully available triangles. Unmasked area also includes the free part of partially masked triangles. "
                       "Automatic breasts uses breast bone weights to limit compression to the cups. "
                       "Automatic cuffs finds the top of sleeves and stockings using upper arm or thigh weights. "
                       "Lattice fits a box around the pressing shapes and limits the spread of contact. "
                       "Open edges uses twice the depth falloff width around the original garment edges."));
    fields->Add(area, 0, wxEXPAND);
    auto field = [&](const wxString& label, double value, double minimum) {
        fields->Add(new wxStaticText(&dlg, wxID_ANY, label), 0, wxALIGN_CENTER_VERTICAL);
        auto* spin = new wxSpinCtrlDouble(&dlg, wxID_ANY, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxSP_ARROW_KEYS, minimum, 10.0, value, 0.05);
        spin->SetDigits(2);
        fields->Add(spin, 0, wxEXPAND);
        return spin;
    };
    auto* depth = field(_("Depth"), options.depth, 0.01);
    auto* width = field(_("Depth falloff width"), options.depthWidth, 0.05);
    auto* bulge = field(_("Edge bulge"), options.bulge, 0.0);
    fields->Add(new wxStaticText(&dlg, wxID_ANY, _("Bulge (%)")), 0, wxALIGN_CENTER_VERTICAL);
    auto* bulgeRow = new wxBoxSizer(wxHORIZONTAL);
    auto bulgeSide = [&](const wxString& label, float scale) {
        bulgeRow->Add(new wxStaticText(&dlg, wxID_ANY, label), 0, wxALIGN_CENTER_VERTICAL | wxRIGHT, 4);
        auto* spin = new wxSpinCtrlDouble(&dlg, wxID_ANY, wxEmptyString, wxDefaultPosition, dlg.FromDIP(wxSize(72, -1)),
                                          wxSP_ARROW_KEYS, 0, 200, 100 * scale, 5);
        spin->SetDigits(0);
        bulgeRow->Add(spin, 1, wxEXPAND);
        return spin;
    };
    auto* upper = bulgeSide(_("Upper"), options.upperBulge);
    bulgeRow->AddSpacer(8);
    auto* lower = bulgeSide(_("Lower"), options.lowerBulge);
    upper->SetToolTip(_("Scale the bulge above the garment. 100% keeps the Edge bulge setting."));
    lower->SetToolTip(_("Scale the bulge below the garment. Automatic cuffs have only an upper rim."));
    fields->Add(bulgeRow, 0, wxEXPAND);
    auto* bulgeWidth = field(_("Bulge width"), options.bulgeWidth, 0.05);
    auto* contact = field(_("Contact distance"), options.contactDistance, 0.01);
    auto* tent = field(_("Gap under fabric"), options.tentDistance, 0.0);
    auto* radius = field(_("Smoothing radius"), 2.5, 0.05);
    layout->Add(fields, 0, wxALL | wxEXPAND, 10);

    SqueezeLattice cage;
    auto* cageFields = new wxFlexGridSizer(2, 5, 10);
    cageFields->AddGrowableCol(1);
    std::vector<wxSpinCtrlDouble*> cageSpins;
    auto cageRow = [&](const wxString& label, int count, double value, double low, double high, double step) {
        cageFields->Add(new wxStaticText(&dlg, wxID_ANY, label), 0, wxALIGN_CENTER_VERTICAL);
        auto* row = new wxBoxSizer(wxHORIZONTAL);
        for (int i = 0; i < count; i++) {
            auto* spin = new wxSpinCtrlDouble(&dlg, wxID_ANY, wxEmptyString, wxDefaultPosition, dlg.FromDIP(wxSize(80, -1)),
                                              wxSP_ARROW_KEYS, low, high, value, step);
            spin->SetDigits(2);
            row->Add(spin, 1, wxEXPAND);
            cageSpins.push_back(spin);
        }
        cageFields->Add(row, 0, wxEXPAND);
    };
    cageRow(_("Lattice expansion"), 1, cage.expansion, 0, 100, .1);
    cageRow(_("Exterior falloff"), 1, cage.falloff, .01, 100, .1);
    cageRow(_("Offset XYZ"), 3, 0, -1000, 1000, .1);
    cageRow(_("Degrees XYZ"), 3, 0, -360, 360, 1);
    cageRow(_("Scale UVW"), 3, 1, .01, 10, .05);
    auto* showCage = new wxCheckBox(&dlg, wxID_ANY, _("Show lattice"));
    showCage->SetValue(true);
    showCage->SetToolTip(_("Preview the full-strength box. Expansion adds space on each side before scaling. "
                           "Outside the box, movement fades to zero over the exterior falloff distance."));
    cageFields->Add(showCage);
    auto* mirrorX = new wxCheckBox(&dlg, wxID_ANY, _("X Mirror"));
    mirrorX->SetToolTip(_("Fit one side and reflect its lattice across world X = 0. Each side uses its own contact and masks."));
    cageFields->Add(mirrorX);
    layout->Add(cageFields, 0, wxLEFT | wxRIGHT | wxBOTTOM | wxEXPAND, 10);
    layout->Hide(cageFields);
    auto useLattice = [&]() { return static_cast<SqueezeArea>(area->GetSelection()) == SqueezeArea::Lattice; };

    auto* patch = new wxCheckBox(&dlg, wxID_ANY, _("Generate skin patch"));
    patch->SetToolTip(_("Preview and Create Slider use the same subdivided patch. It keeps both squeeze and bulge in every pressure area."));
    auto* previewBody = new wxCheckBox(&dlg, wxID_ANY, _("Preview body"));
    previewBody->Disable();
    previewBody->SetToolTip(_("Show the underlying reference instead of the patch preview. The heatmap always shows the original pressure."));
    auto* patchRow = new wxBoxSizer(wxHORIZONTAL);
    patchRow->Add(patch, 0, wxRIGHT, 10);
    patchRow->Add(previewBody);
    layout->Add(patchRow, 0, wxLEFT | wxRIGHT | wxBOTTOM, 10);

    auto* patchFields = new wxFlexGridSizer(3, 5, 10);
    patchFields->AddGrowableCol(2);
    auto patchField = [&](wxCheckBox* check, const wxString& label, double value, double minimum) {
        patchFields->Add(check, 0, wxALIGN_CENTER_VERTICAL);
        patchFields->Add(new wxStaticText(&dlg, wxID_ANY, label), 0, wxALIGN_CENTER_VERTICAL);
        auto* spin = new wxSpinCtrlDouble(&dlg, wxID_ANY, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxSP_ARROW_KEYS, minimum, 10, value, .01);
        spin->SetDigits(2);
        spin->Disable();
        patchFields->Add(spin, 0, wxEXPAND);
        return spin;
    };
    auto* compensate = new wxCheckBox(&dlg, wxID_ANY, _("Compensate squeeze"));
    auto* extraLift = patchField(compensate, _("Extra lift"), options.extraLift, -10);
    compensate->SetToolTip(_("Lift the groove, bulge and checked followers together to clear the original body."));
    extraLift->SetToolTip(_("Add to the automatic lift in NIF units. Negative values reduce it. Zero uses the measured depth."));
    auto* affectBody = new wxCheckBox(&dlg, wxID_ANY, _("Affect original body"));
    auto* bodyGap = patchField(affectBody, _("Body gap"), options.bodyGap, 0);
    affectBody->SetToolTip(_("Move the original body inward only where it would poke through the patch or leave too little gap."));
    bodyGap->SetToolTip(_("Inward gap in NIF units at full strength. The body recedes further where its triangles span a crease."));
    layout->Add(patchFields, 0, wxLEFT | wxRIGHT | wxBOTTOM | wxEXPAND, 10);
    layout->Hide(patchFields);
    auto* display = new wxBoxSizer(wxHORIZONTAL);
    auto* automatic = new wxCheckBox(&dlg, wxID_ANY, _("Auto preview"));
    auto* heatmap = new wxCheckBox(&dlg, wxID_ANY, _("Heatmap (red in, green out)"));
    automatic->SetToolTip(_("Preview after you change a setting. Show Original pauses the preview until the next change."));
    heatmap->SetToolTip(_("Gray is zero. Full color is one NIF unit or more. Red shows inward pressure and green shows the outward bulge."));
    display->Add(automatic, 0, wxRIGHT, 10);
    display->Add(heatmap);
    layout->Add(display, 0, wxLEFT | wxRIGHT | wxBOTTOM, 10);
    auto* note = new wxStaticText(&dlg, wxID_ANY, _("Uses the current slider values and masks.\nSave the reference with the outfit to include the effect."));
    layout->Add(note, 0, wxLEFT | wxRIGHT, 10);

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
    dlg.SetSizerAndFit(layout);
    dlg.CenterOnParent();

    // Preview changes only the viewport. Cancel leaves the slider data, masks and redo history alone.
    wxTimer timer(&dlg);
    reset->Disable();
    const wxString originalNote = note->GetLabel();
    auto updateNote = [&]() {
        if (!patch->IsChecked())
            note->SetLabel(originalNote);
        else if (affectBody->IsChecked())
            note->SetLabel(_("The reference recedes only where needed.\nSave the reference with the outfit to include its movement."));
        else if (!compensate->IsChecked())
            note->SetLabel(_("The original body can show through the squeeze.\nEnable compensation or affect the original body for clearance."));
        else
            note->SetLabel(_("The original reference stays unchanged.\nSave the accessory without the full reference."));
        dlg.Layout();
    };
    auto useCuffs = [&]() { return static_cast<SqueezeArea>(area->GetSelection()) == SqueezeArea::Cuffs; };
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
                               upper->GetValue(), useCuffs() ? 100.0 : lower->GetValue(), std::move(thin));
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
    auto setHeatmap = [&](bool enabled) {
        showPrevious(enabled);
        auto view = displaySettings;
        if (enabled) {
            for (const auto& change : state->usss) {
                auto& item = shown.at(change.shapeName);
                item.ShowHeatmap(change, item.shape == body && std::get<3>(last) ? &plan.pressure : nullptr);
                if (item.shape == body && patchPreview.skin.mesh)
                    patchPreview.skin.ShowHeatmap(change, &plan.heat);
            }
            view.vertexColors = true;
            view.textures = view.tints = view.mask = view.weightColors = false;
        }
        else {
            patchPreview.skin.RestoreColors();
            for (auto& entry : shown)
                entry.second.RestoreColors();
        }
        glView->gls.SetDisplaySettings(view);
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
        if (heatmap->IsChecked())
            setHeatmap(false);
        patchPreview.Clear(glView->gls);
        for (auto& [name, item] : shown)
            glView->UpdateMeshVertices(name, &item.original, false, true, false);
        shown.clear();
        glView->Render();
    };

    // The dialog is modal. The same solution can be shown again or committed until its inputs change.
    auto prepare = [&](bool autoUpdate) {
        timer.Stop();
        auto next = settings();
        const bool unchanged = next == last;
        if (unchanged && (autoUpdate || !shown.empty()))
            return false;
        if (!prepared || !unchanged) {
            last = std::move(next);
            const auto& [covers, followers, mode, makePatch, d, w, b, bw, dist, gap, smoothing, placement, mirrored,
                         liftPatch, moveBody, lift, gapUnderPatch, upperPercent, lowerPercent, thin] = last;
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
            updateNote();
        }
        if (!prepared->ok) {
            restore();
            if (useLattice() && cage.grid.dimensions.x > 0) {
                drawCage();
                glView->Render();
                reset->Enable();
            }
            const wxString error = wxString::FromUTF8(prepared->error);
            if (autoUpdate) {
                note->SetLabel(error);
                note->Wrap(dlg.GetClientSize().x - 20);
                dlg.Layout();
            }
            else
                wxMessageBox(error, _("Squeeze"), wxOK | wxICON_WARNING, &dlg);
        }
        return prepared->ok;
    };
    auto displayPreview = [&]() {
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
                item.RestoreColors();
                patchPreview.Show(glView->gls, *item.mesh, plan);
            }
            else {
                for (const auto& diff : showBody ? plan.bodyDiffs : change.restDiffs)
                    verts[diff.first] += diff.second;
            }
            glView->UpdateMeshVertices(name, &verts, false, true, false);
        }
        // A follower may have been unchecked or lost contact.
        for (auto& [name, item] : previous) {
            item.RestoreColors();
            glView->UpdateMeshVertices(name, &item.original, false, true, false);
        }
        if (heatmap->IsChecked())
            setHeatmap(true);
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
    auto changed = [&](wxCommandEvent&) {
        if (automatic->IsChecked())
            timer.StartOnce(180);
    };
    std::vector<wxSpinCtrlDouble*> spins{depth, width, bulge, upper, lower, bulgeWidth, contact, tent, radius, extraLift, bodyGap};
    spins.insert(spins.end(), cageSpins.begin(), cageSpins.end());
    for (auto* spin : spins) {
        spin->Bind(wxEVT_TEXT, changed);
        spin->Bind(wxEVT_SPINCTRLDOUBLE, changed);
    }
    mirrorX->Bind(wxEVT_CHECKBOX, changed);
    roles->Bind(wxEVT_DATAVIEW_ITEM_VALUE_CHANGED, changed);
    area->Bind(wxEVT_CHOICE, [&](wxCommandEvent& event) {
        lower->Enable(!useCuffs());
        if (showCage->IsShown() != useLattice()) {
            restore();
            layout->Show(cageFields, useLattice());
            layout->SetSizeHints(&dlg);
            dlg.Layout();
        }
        changed(event);
    });
    showCage->Bind(wxEVT_CHECKBOX, [&](wxCommandEvent&) {
        if (reset->IsEnabled()) {
            drawCage();
            glView->Render();
        }
    });
    auto patchChanged = [&](wxCommandEvent& event) {
        extraLift->Enable(compensate->IsChecked());
        bodyGap->Enable(affectBody->IsChecked());
        const bool showBody = patch->IsChecked() && affectBody->IsChecked();
        previewBody->Enable(showBody);
        if (!showBody)
            previewBody->SetValue(false);
        if (!automatic->IsChecked())
            restore();
        updateNote();
        changed(event);
    };
    compensate->Bind(wxEVT_CHECKBOX, patchChanged);
    affectBody->Bind(wxEVT_CHECKBOX, patchChanged);
    patch->Bind(wxEVT_CHECKBOX, [&](wxCommandEvent& event) {
        layout->Show(patchFields, patch->IsChecked());
        layout->SetSizeHints(&dlg);
        patchChanged(event);
    });
    automatic->Bind(wxEVT_CHECKBOX, [&](wxCommandEvent&) { timer.Stop(); });
    dlg.Bind(wxEVT_TIMER, [&](wxTimerEvent&) {
        if (!automatic->IsChecked())
            return;
        for (auto* spin : spins) {
            if (!spin->IsShown() || !spin->IsEnabled())
                continue;
            double value;
            if (!spin->GetTextValue().ToDouble(&value) || !std::isfinite(value) || value < spin->GetMin() || value > spin->GetMax())
                return;
        }
        showPreview(true);
    }, timer.GetId());
    heatmap->Bind(wxEVT_CHECKBOX, [&](wxCommandEvent&) {
        if (shown.empty())
            return;
        setHeatmap(heatmap->IsChecked());
        glView->Render();
    });
    preview->Bind(wxEVT_BUTTON, [&](wxCommandEvent&) { showPreview(false); });
    reset->Bind(wxEVT_BUTTON, [&](wxCommandEvent&) { restore(); });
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
        dlg.EndModal(wxID_OK);
    });
    {
        wxEventBlocker blockCommands(this, wxEVT_MENU);
        wxEventBlocker blockKeys(glView, wxEVT_CHAR_HOOK);
        if (dlg.ShowModal() != wxID_OK || (state->usss.empty() && state->deletedShapes.empty())) {
            restore();
            return;
        }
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
