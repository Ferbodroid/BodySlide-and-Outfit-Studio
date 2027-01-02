/*
BodySlide and Outfit Studio
See the included LICENSE file
*/

#pragma once

#include "GLPanel.h"
#include "ShrinkwrapInteraction.h"

#include <algorithm>
#include <optional>
#include <wx/scrolwin.h>
#include <wx/spinctrl.h>
#include <wx/wx.h>

namespace AdaptiveShrinkwrap {

class ShrinkwrapDialog final : public wxDialog {
	using Spin = wxSpinCtrlDouble;
	wxGLPanel& editorView;
	std::vector<std::string> names;
	wxGLCanvas* canvas;
	std::unique_ptr<wxGLContext> context;
	GLSurface view;
	Mesh* target = nullptr;
	ProjectionBatch& batch;
	std::vector<Mesh*> previews;
	OutfitProject& project;
	const UndoStateProject& edit;
	const Mesh& sourceMesh;
	wxBoxSizer *latticeControls, *sectionControls, *attachmentControls, *vectorRow;
	wxChoice* tool;
	ToolMode ModeSelected() const { return static_cast<ToolMode>(tool->GetSelection()); }
	bool Direct() const { return ModeSelected() == ToolMode::Projection; }
	bool CageMode() const { return ModeSelected() == ToolMode::Lattice || ModeSelected() == ToolMode::Sections; }
	bool CageVisible() const { return CageMode() && showCage->IsChecked(); }
	void ConfigureMode();
	void ShowSurfaces();
	void UpdateRegion();
	// Direct vertex groups use the captured garment, not cage indices.
	std::optional<VertexPattern> pattern;
	VertexGroups groups;
	VertexGroup vertices;
	wxBoxSizer *groupControls, *pickControls;
	wxCheckBox* pickVertices;
	wxChoice* group;
	wxButton* removeGroup;
	bool GroupMode() const { return Direct() && preserve->IsChecked() && batch.Size() == 1; }
	bool Picking() const { return GroupMode() && pickVertices->IsChecked(); }
	bool AttachmentControls() const { return !Direct() || GroupMode(); }
	VertexGroup& SelectionPoints() { return Picking() ? vertices : selected; }
	void VertexSelectionChanged();
	void AddGroup(bool repeat);
	void RefreshGroups(int active);
	void ChooseGroup();
	void DrawGroups();
	wxChoice* projectionDirection;
	wxCheckBox* preserve;
	wxSizer* castRow;
	Direction DirectionMode() const {
		if (!Direct())
			return ModeSelected() == ToolMode::Sections ? static_cast<Direction>(direction->GetSelection()) : Direction::None;
		if (preserve->IsChecked())
			return Direction::Nearest;
		const Direction modes[] = {Direction::Nearest, Direction::Model, Direction::SourceNormal, Direction::ReferenceNormal};
		int index = projectionDirection->GetSelection();
		return index == wxNOT_FOUND ? Direction::None : modes[index];
	}
	void CastGuide();
	wxCheckBox *showSurface, *transparent, *wireframe, *showReference, *useMask, *includeAttachments;
	Session session;
	const Faces& faces;
	const std::vector<float> noMask;
	std::vector<size_t> masked, selected;
	CageHistory history;
	bool selecting = false, boxing = false, boxTool = false;
	bool addSelection = false, subtractSelection = false;
	wxPoint anchor;
	int pressed = -1;
	std::vector<size_t> BoxSelection();
	std::vector<ScreenControl> ScreenPoints();
	void BoxOutline();
	void SelectAll(Selection mode);
	void EndSelection(bool cancel);
	void SetBoxTool(bool active);
	void SavePreset();
	void LoadPreset();
	int GroupAt(wxPoint pos, bool cycle) const;
	int ReferenceIndex(const std::string& name) const;
	bool BindSet(const std::vector<RegionSettings>& settings, std::vector<Region>& result);
	void RefreshRegions(int active);
	enum class BindAction { Unmasked, Masked, Cage, First, Last, Selected, Remaining, Update, Rebind };
	void DetachGroup();
	wxBoxSizer* gridControls;
	wxCheckBox* gridSettings;
	ProjectionSurface projection;
	int prepared = -1, displayed = -1, displayedReference = -1;
	wxChoice *operation, *layer, *reference, *region, *behavior, *along, *contact, *body, *direction, *cast, *side;
	wxCheckBox *showCage, *localAxes, *showRegions, *showSections;
	wxStaticText *message, *selectionLabel;
	bool fitted = true, validSections = false;
	int navigation = wxMOUSE_BTN_NONE;
	int emphasis = 0;
	void Frame();
	void Guides();
	void Segments(const std::string& name, const Points& ends, Vector3 color);
	void NavigationEnd();
	wxDialog* helpWindow = nullptr;
	void ShowHelp();
	void Key(wxKeyEvent& e);
	wxButton *apply, *removeRegion, *rebind, *detachGroup;
	wxButton *addSelected, *addRemaining, *addCage, *addMasked;
	wxBoxSizer* addSections;
	Spin* projectionInfluence;
	Spin *center[3], *angles[3], *size[3], *resolution[3], *axis[3], *falloff, *strength, *influence, *reach, *rows, *distance, *offset;
	wxScrolledWindow* panel;
	wxBoxSizer* controls;
	bool editing = false;
	int hover = -1;
	int handleType = -1;
	bool localHandles = false;
	wxPoint last;
	Mesh handles;
	TB_XForm brush;
	UndoStateProject stroke;
	TweakPickInfo pick;
	Points before;
	float handleSize = 1;
	bool dragging = false;
	Vector3 pivot;
	GizmoFrame frame;
	wxBoxSizer* Row(const wxString& label);
	wxChoice* Choice(const wxString& label, const wxArrayString& items, int initial = 0);
	Spin* Number(wxBoxSizer* row, double value, double min, double max, double step = .1);
	wxCheckBox* Check(const wxString& label, bool on);
	template<class F>
	wxButton* Button(wxBoxSizer* row, const wxString& label, F action) {
		auto button = new wxButton(panel, wxID_ANY, label, wxDefaultPosition, wxDefaultSize, wxBU_EXACTFIT);
		row->Add(button, 1, wxALL, 2);
		button->Bind(wxEVT_BUTTON, [action](wxCommandEvent&) { action(); });
		return button;
	}
	void Place(const Points& rest);
	void Heading(const wxString& label) {
		auto text = new wxStaticText(panel, wxID_ANY, label);
		text->SetFont(text->GetFont().Bold());
		controls->Add(text, 0, wxLEFT | wxTOP, 5);
	}
	void SelectLayer();
	void BindRegions(BindAction action);
	void InspectRegion();
	void ShowSelection() {
		ShowSurfaces();
		Draw();
	}
	void Slice(bool initial = false);
	void PreviewResult();
	void UpdatePreview(size_t i, const Points& points) {
		auto m = previews[i];
		std::copy(points.begin(), points.end(), m->verts.get());
		m->QueueUpdate(Mesh::UpdateType::Position);
		m->FacetNormals();
	}
	void ErrorText(const wxString& reason) {
		message->SetLabel(reason);
		message->SetToolTip(reason);
		apply->Disable();
	}
	Mesh* Solid(const std::string& name, const Points& vertices, const Faces& triangles, Vector3 color);
	void PointsOverlay(const std::string& name, const Points& points, Vector3 color, int level);
	void Draw();
	void Gizmo();
	void Paint(wxPaintEvent&);
	void Down(wxMouseEvent&);
	void Motion(wxMouseEvent&);
	void Finish(bool cancel);
	int Hit(wxPoint pos, int after = -1);
	Vector3 World(Vector3 p) const { return session.grid.center + session.grid.rotation * p; }

public:
	ShrinkwrapDialog(wxWindow* parent, wxGLPanel& source, const std::vector<Mesh*>& meshes, ProjectionBatch& snapshots, Mesh* base,
					 OutfitProject& owner, const UndoStateProject& state);
	~ShrinkwrapDialog() override {
		if (canvas->HasCapture())
			canvas->ReleaseMouse();
		if (target)
			view.Cleanup();
		editorView.gls.SetContext();
	}
	void EndModal(int code) override {
		// GTK requires the canvas to remain shown while its GL resources are freed.
		if (canvas->HasCapture())
			canvas->ReleaseMouse();
		if (target) {
			view.Cleanup();
			target = nullptr;
		}
		wxDialog::EndModal(code);
	}
	bool Changes(const std::vector<Mesh*>& meshes, std::vector<UndoStateShape>& changes);
};

} // namespace AdaptiveShrinkwrap
